#include "control_api.hpp"

#include <boost/asio/ip/tcp.hpp>
#include <boost/asio/post.hpp>
#include <boost/asio/steady_timer.hpp>
#include <boost/beast/core.hpp>
#include <boost/beast/http.hpp>
#include <boost/beast/websocket.hpp>

#include <chrono>
#include <deque>
#include <set>
#include <thread>

namespace beast     = boost::beast;
namespace http      = beast::http;
namespace websocket = beast::websocket;
namespace net       = boost::asio;
using tcp  = net::ip::tcp;
using json = nlohmann::json;

namespace
{
constexpr size_t WS_MAX_QUEUE = 64;   // messages buffered for a slow client before it is dropped

using Request = http::request<http::string_body>;

std::string makeMsg(const std::string& topic, json data)
{
    auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
    json m = {{"topic", topic}, {"time", ms}};
    m["data"] = std::move(data);
    return m.dump();
}

std::string pathOf(beast::string_view target)
{
    std::string t(target);
    return t.substr(0, t.find('?'));
}

std::string queryParam(beast::string_view target, const std::string& key)
{
    std::string t(target);
    auto q = t.find('?');
    if (q == std::string::npos) return "";
    std::string qs = t.substr(q + 1);
    size_t pos = 0;
    while (true)
    {
        auto amp = qs.find('&', pos);
        std::string kv = qs.substr(pos, amp == std::string::npos ? std::string::npos : amp - pos);
        auto eq = kv.find('=');
        if (eq != std::string::npos && kv.substr(0, eq) == key) return kv.substr(eq + 1);
        if (amp == std::string::npos) return "";
        pos = amp + 1;
    }
}

// "all" / missing / -1 → -1 ; integer or numeric string → index
bool parseCamera(const json& v, int& idx)
{
    if (v.is_null() || (v.is_string() && v.get<std::string>() == "all")) { idx = -1; return true; }
    if (v.is_number_integer()) { idx = v.get<int>(); return idx >= -1; }
    if (v.is_string())
    {
        try { idx = std::stoi(v.get<std::string>()); return idx >= 0; } catch (...) {}
    }
    return false;
}
} // namespace

class WsSession;

struct ControlApi::Impl
{
    int             port;
    std::string     token;
    ControlApiHooks hooks;

    // Declared before ioc: sessions are destroyed with the io_context's pending
    // handlers and unregister themselves from this set in their destructor.
    std::set<WsSession*> sessions;   // touched on the I/O thread only

    net::io_context ioc{1};
    tcp::acceptor   acceptor{ioc};
    std::thread     thread;

    void log(const std::string& m) { if (hooks.log) hooks.log("API: " + m); }

    bool authorized(const Request& req) const
    {
        if (token.empty()) return true;
        if (std::string(req[http::field::authorization]) == "Bearer " + token) return true;
        return queryParam(req.target(), "token") == token;
    }

    // Shared by HTTP and WS. Returns the reply body; http_status for HTTP callers.
    json restart(const json& camera, unsigned& http_status)
    {
        int idx = -1;
        if (!parseCamera(camera, idx) || !hooks.restartCamera(idx))
        {
            http_status = 404;
            return {{"ok", false}, {"error", "no such camera"}};
        }
        http_status = 202;   // accepted — progress arrives as "event" messages / in /api/status
        return {{"ok", true}, {"restarting", idx < 0 ? json("all") : json(idx)}};
    }

    void restartProcessSoon()
    {
        // Let the reply reach the client before the process goes away
        auto t = std::make_shared<net::steady_timer>(ioc, std::chrono::milliseconds(300));
        t->async_wait([this, t](beast::error_code) { if (hooks.restartProcess) hooks.restartProcess(); });
    }

    void doAccept();
};

// ─────────────────────────────────────────────────────────────
// WebSocket session
// ─────────────────────────────────────────────────────────────
class WsSession : public std::enable_shared_from_this<WsSession>
{
    ControlApi::Impl&                                api;
    websocket::stream<beast::tcp_stream>             ws;
    beast::flat_buffer                               buffer;
    Request                                          upgrade_req;
    std::deque<std::shared_ptr<const std::string>>   queue;
    bool registered = false;
    bool dropped    = false;

public:
    WsSession(tcp::socket&& s, ControlApi::Impl& a) : api(a), ws(std::move(s)) {}
    ~WsSession() { if (registered) api.sessions.erase(this); }

    void run(Request req)
    {
        upgrade_req = std::move(req);
        beast::get_lowest_layer(ws).expires_never();   // websocket has its own timeouts
        ws.set_option(websocket::stream_base::timeout::suggested(beast::role_type::server));
        ws.set_option(websocket::stream_base::decorator([](websocket::response_type& r) {
            r.set(http::field::server, "zed-sender");
        }));
        ws.async_accept(upgrade_req, [self = shared_from_this()](beast::error_code ec) { self->onAccept(ec); });
    }

    void send(std::shared_ptr<const std::string> m)
    {
        if (dropped) return;
        if (queue.size() >= WS_MAX_QUEUE)
        {
            // Client isn't reading — drop it rather than buffer without limit
            dropped = true;
            beast::get_lowest_layer(ws).close();
            return;
        }
        queue.push_back(std::move(m));
        if (queue.size() == 1) doWrite();
    }

private:
    void onAccept(beast::error_code ec)
    {
        if (ec) return;
        registered = true;
        api.sessions.insert(this);
        send(std::make_shared<const std::string>(makeMsg("status", api.hooks.status())));
        doRead();
    }

    void doRead()
    {
        ws.async_read(buffer, [self = shared_from_this()](beast::error_code ec, size_t) { self->onRead(ec); });
    }

    void onRead(beast::error_code ec)
    {
        if (ec) return;   // closed / timed out — session ends when the last handler drops it
        std::string text = beast::buffers_to_string(buffer.data());
        buffer.consume(buffer.size());
        handle(text);
        doRead();
    }

    void handle(const std::string& text)
    {
        json reply = {{"ok", true}};
        try
        {
            json cmd = json::parse(text);
            if (!cmd.is_object()) throw std::runtime_error("expected a JSON object");
            if (cmd.contains("id")) reply["id"] = cmd["id"];
            std::string op = cmd.value("op", "");
            reply["op"] = op;

            if (op == "status")
                reply["status"] = api.hooks.status();
            else if (op == "ping")
                reply["pong"] = true;
            else if (op == "restart")
            {
                unsigned st = 0;
                json r = api.restart(cmd.contains("camera") ? cmd["camera"] : json(), st);
                for (auto& [k, v] : r.items()) reply[k] = v;
            }
            else if (op == "restart_service")
            {
                reply["message"] = "process exiting; systemd restarts it";
                api.restartProcessSoon();
            }
            else
            {
                reply["ok"]    = false;
                reply["error"] = "unknown op (use status, restart, restart_service, ping)";
            }
        }
        catch (const std::exception& e)
        {
            reply["ok"]    = false;
            reply["error"] = std::string("bad request: ") + e.what();
        }
        send(std::make_shared<const std::string>(makeMsg("reply", reply)));
    }

    void doWrite()
    {
        ws.text(true);
        ws.async_write(net::buffer(*queue.front()),
                       [self = shared_from_this()](beast::error_code ec, size_t) { self->onWrite(ec); });
    }

    void onWrite(beast::error_code ec)
    {
        if (ec) { queue.clear(); return; }
        queue.pop_front();
        if (!queue.empty()) doWrite();
    }
};

// ─────────────────────────────────────────────────────────────
// HTTP session (keep-alive; upgrades to WebSocket on /ws)
// ─────────────────────────────────────────────────────────────
class HttpSession : public std::enable_shared_from_this<HttpSession>
{
    ControlApi::Impl&                                   api;
    beast::tcp_stream                                   stream;
    beast::flat_buffer                                  buffer;
    Request                                             req;
    std::shared_ptr<http::response<http::string_body>>  res;
    bool                                                restart_after = false;

public:
    HttpSession(tcp::socket&& s, ControlApi::Impl& a) : api(a), stream(std::move(s)) {}

    void run() { doRead(); }

private:
    void doRead()
    {
        req = {};
        stream.expires_after(std::chrono::seconds(15));
        http::async_read(stream, buffer, req,
                         [self = shared_from_this()](beast::error_code ec, size_t) { self->onRead(ec); });
    }

    void onRead(beast::error_code ec)
    {
        if (ec) return close();

        if (websocket::is_upgrade(req))
        {
            if (pathOf(req.target()) != "/ws") return reply(404, {{"ok", false}, {"error", "WebSocket path is /ws"}});
            if (!api.authorized(req))          return reply(401, {{"ok", false}, {"error", "unauthorized"}});
            std::make_shared<WsSession>(stream.release_socket(), api)->run(std::move(req));
            return;
        }
        route();
    }

    void route()
    {
        const std::string path = pathOf(req.target());
        const auto method = req.method();

        if (method == http::verb::options) return reply(204, nullptr);   // CORS preflight
        if (path == "/api/health")         return reply(200, {{"ok", true}});
        if (!api.authorized(req))          return reply(401, {{"ok", false}, {"error", "unauthorized"}});

        if (path == "/api/status")
        {
            if (method != http::verb::get) return reply(405, {{"ok", false}, {"error", "use GET"}});
            return reply(200, api.hooks.status());
        }

        // /api/cameras/restart  or  /api/cameras/{n}/restart
        const std::string pfx = "/api/cameras/", sfx = "restart";
        if (path.rfind(pfx, 0) == 0 && path.size() >= pfx.size() + sfx.size()
            && path.compare(path.size() - sfx.size(), sfx.size(), sfx) == 0)
        {
            if (method != http::verb::post) return reply(405, {{"ok", false}, {"error", "use POST"}});
            std::string mid = path.substr(pfx.size(), path.size() - pfx.size() - sfx.size());
            json cam;   // null → all
            if (!mid.empty())
            {
                if (mid.back() != '/') return reply(404, {{"ok", false}, {"error", "not found"}});
                mid.pop_back();
                cam = mid;
            }
            unsigned st = 0;
            json body = api.restart(cam, st);
            return reply(st, body);
        }

        if (path == "/api/service/restart")
        {
            if (method != http::verb::post) return reply(405, {{"ok", false}, {"error", "use POST"}});
            restart_after = true;
            return reply(202, {{"ok", true}, {"message", "process exiting; systemd restarts it"}});
        }

        reply(404, {{"ok", false}, {"error", "not found"}});
    }

    void reply(unsigned status, const json& body)
    {
        res = std::make_shared<http::response<http::string_body>>(static_cast<http::status>(status), req.version());
        res->set(http::field::server, "zed-sender");
        res->set(http::field::access_control_allow_origin, "*");
        res->set(http::field::access_control_allow_headers, "Authorization, Content-Type");
        res->set(http::field::access_control_allow_methods, "GET, POST, OPTIONS");
        if (!body.is_null())
        {
            res->set(http::field::content_type, "application/json");
            res->body() = body.dump();
        }
        res->keep_alive(req.keep_alive());
        res->prepare_payload();
        http::async_write(stream, *res,
                          [self = shared_from_this()](beast::error_code ec, size_t) { self->onWrite(ec); });
    }

    void onWrite(beast::error_code ec)
    {
        if (restart_after) { restart_after = false; api.restartProcessSoon(); }
        if (ec || !res->keep_alive()) return close();
        res.reset();
        doRead();
    }

    void close()
    {
        beast::error_code ec;
        stream.socket().shutdown(tcp::socket::shutdown_send, ec);
    }
};

// ─────────────────────────────────────────────────────────────
// ControlApi
// ─────────────────────────────────────────────────────────────
void ControlApi::Impl::doAccept()
{
    acceptor.async_accept([this](beast::error_code ec, tcp::socket s) {
        if (ec == net::error::operation_aborted) return;
        if (!ec) std::make_shared<HttpSession>(std::move(s), *this)->run();
        doAccept();
    });
}

ControlApi::ControlApi(int port, std::string token, ControlApiHooks hooks)
    : d(std::make_unique<Impl>())
{
    d->port  = port;
    d->token = std::move(token);
    d->hooks = std::move(hooks);
}

ControlApi::~ControlApi() { stop(); }

bool ControlApi::start()
{
    beast::error_code ec;
    tcp::endpoint ep{net::ip::address_v4::any(), static_cast<unsigned short>(d->port)};
    d->acceptor.open(ep.protocol(), ec);
    if (!ec) d->acceptor.set_option(net::socket_base::reuse_address(true), ec);
    if (!ec) d->acceptor.bind(ep, ec);
    if (!ec) d->acceptor.listen(net::socket_base::max_listen_connections, ec);
    if (ec)
    {
        d->log("cannot listen on port " + std::to_string(d->port) + ": " + ec.message());
        return false;
    }

    d->doAccept();
    d->thread = std::thread([this] {
        // A throwing hook must not take the whole sender down with it
        while (true)
        {
            try { d->ioc.run(); return; }
            catch (const std::exception& e) { d->log(std::string("handler error: ") + e.what()); }
        }
    });
    return true;
}

void ControlApi::stop()
{
    if (!d->thread.joinable()) return;
    d->ioc.stop();
    d->thread.join();
}

void ControlApi::publish(const std::string& topic, json payload)
{
    auto m = std::make_shared<const std::string>(makeMsg(topic, std::move(payload)));
    net::post(d->ioc, [this, m] {
        auto copy = d->sessions;   // send() may drop a session
        for (auto* s : copy) s->send(m);
    });
}
