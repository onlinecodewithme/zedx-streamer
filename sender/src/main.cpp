///////////////////////////////////////////////////////////////////////////
//
// ZED Multi-Camera Network Streamer (Sender)
// Streams all connected ZED stereo cameras on individual UDP/H.265 ports.
// Receiver can connect using: <sender-ip>:<port>
//
// Port assignment (default):
//   Camera 0  → 30000
//   Camera 1  → 30002
//   Camera 2  → 30004
//   Camera 3  → 30006
//
///////////////////////////////////////////////////////////////////////////

#include <iostream>
#include <string>
#include <thread>
#include <vector>
#include <atomic>
#include <csignal>
#include <chrono>
#include <iomanip>
#include <sstream>
#include <mutex>
#include <algorithm>
#include <memory>
#include <cstring>
#include <cstdlib>
#include <cstddef>

#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include <fstream>

#include <sl/Camera.hpp>
#include <nlohmann/json.hpp>

#include "control_api.hpp"

// ─────────────────────────────────────────────────────────────
// Configuration — edit these to match your setup
// ─────────────────────────────────────────────────────────────
static constexpr int    BASE_PORT        = 30000;  // first camera port; each camera uses BASE_PORT + 2*idx
static constexpr int    CAMERA_FPS       = 30;     // capture FPS (15 / 30 / 60 / 120)
static constexpr int    STREAM_BITRATE   = 8000;   // kbps per camera  (increase for better quality)
static constexpr int    STREAM_CHUNK     = 16384;  // UDP chunk size in bytes
static constexpr sl::STREAMING_CODEC CODEC = sl::STREAMING_CODEC::H265;
// Resolution: AUTO lets the SDK pick the native ZED X resolution (HD1200 @ 30fps)
// DO NOT USE SVGA on ZED X for 4 cameras — it forces NvVIC hardware downscaling
// which exhausts the Jetson's pinned memory pool and causes "failed to unpin memory" errors.
static constexpr sl::RESOLUTION RESOLUTION = sl::RESOLUTION::AUTO;

// ─────────────────────────────────────────────────────────────
// Resilience tuning — startup retry + per-camera auto-reconnect
// ─────────────────────────────────────────────────────────────
static constexpr int OPEN_MAX_ATTEMPTS        = 5;     // startup open attempts per camera
static constexpr int OPEN_RETRY_DELAY_S       = 3;     // wait between startup attempts
static constexpr int GRAB_ERROR_GRACE_S       = 10;    // let the SDK self-recover this long before we tear the camera down
static constexpr int RECONNECT_BACKOFF_MS     = 500;   // first wait before a reopen attempt
static constexpr int RECONNECT_BACKOFF_MAX_MS = 8000;  // cap for exponential backoff
// A camera thread that makes no progress at all for this long is stuck inside
// the SDK (grab()/open() blocked). A thread can't be killed safely, so the
// whole process exits and systemd restarts it cleanly.
static constexpr int HANG_TIMEOUT_S           = 45;
static constexpr int OPEN_SETTLE_S            = 3;     // pause after an open before the next camera may open

// ─────────────────────────────────────────────────────────────
// Remote control API (HTTP + WebSocket) — see control_api.hpp
//   ZED_API_PORT   port to listen on (default 8091, 0 = disabled)
//   ZED_API_TOKEN  if set, required as "Bearer <token>" or ?token=<token>
// ─────────────────────────────────────────────────────────────
static constexpr int DEFAULT_API_PORT         = 8091;

// ─────────────────────────────────────────────────────────────
// Global shutdown flag
// ─────────────────────────────────────────────────────────────
static std::atomic<bool> g_exit{false};

static std::atomic<bool> g_restart_process{false};  // exit was asked for via the API
static ControlApi*       g_api = nullptr;          // set while the API is running

static void sigHandler(int)
{
    // Second Ctrl+C / SIGTERM while shutdown is stuck → leave immediately
    if (g_exit) _exit(EXIT_FAILURE);
    g_exit = true;
}

// ─────────────────────────────────────────────────────────────
// systemd notify (watchdog keep-alive) — minimal sd_notify() without
// libsystemd. No-op when not started by systemd with NOTIFY_SOCKET set.
// ─────────────────────────────────────────────────────────────
static void sdNotify(const char* msg)
{
    const char* path = std::getenv("NOTIFY_SOCKET");
    if (!path || !*path) return;

    sockaddr_un addr{};
    addr.sun_family = AF_UNIX;
    size_t len = std::strlen(path);
    if (len >= sizeof(addr.sun_path)) return;
    std::memcpy(addr.sun_path, path, len);
    if (addr.sun_path[0] == '@') addr.sun_path[0] = '\0';  // abstract socket

    int fd = socket(AF_UNIX, SOCK_DGRAM | SOCK_CLOEXEC, 0);
    if (fd < 0) return;
    sendto(fd, msg, std::strlen(msg), MSG_NOSIGNAL,
           reinterpret_cast<sockaddr*>(&addr),
           static_cast<socklen_t>(offsetof(sockaddr_un, sun_path) + len));
    close(fd);
}

static int64_t nowMs()
{
    return std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

// ─────────────────────────────────────────────────────────────
// Logging helper
// ─────────────────────────────────────────────────────────────
static std::mutex g_logMtx;
static void log(const std::string& msg)
{
    auto now  = std::chrono::system_clock::now();
    auto tt   = std::chrono::system_clock::to_time_t(now);
    std::lock_guard<std::mutex> lk(g_logMtx);
    std::cout << "[" << std::put_time(std::localtime(&tt), "%H:%M:%S") << "] " << msg << "\n";
    std::cout.flush();
}

// ─────────────────────────────────────────────────────────────
// Camera context — bundles everything for one camera thread
// ─────────────────────────────────────────────────────────────
struct CameraCtx
{
    int              index{0};
    int              serial_number{0};
    int              port{0};
    sl::Camera       zed;
    std::thread      thread;
    std::atomic<bool> running{false};
    std::atomic<bool> reconnecting{false};
    std::atomic<uint64_t> frames_grabbed{0};
    std::atomic<uint64_t> frames_dropped{0};
    std::atomic<uint64_t> reconnects{0};
    bool             opened{false};       // camera open when the grab thread starts
    std::atomic<int64_t> heartbeat_ms{0}; // last time the grab thread made progress
    std::atomic<bool>    restart_requested{false};  // set by the control API
    std::atomic<uint64_t> manual_restarts{0};
    std::atomic<float>   fps{0.f};        // measured over the last status interval
    uint64_t             last_frames{0};  // main thread only, for fps
};

// Push a camera event to WebSocket clients (no-op if the API is off)
static void emitEvent(const CameraCtx& ctx, const std::string& event, const std::string& detail = "")
{
    if (!g_api) return;
    nlohmann::json e = {{"camera", ctx.index}, {"serial", ctx.serial_number}, {"event", event}};
    if (!detail.empty()) e["detail"] = detail;
    g_api->publish("event", std::move(e));
}

// Camera opens are serialised across threads: several simultaneous open()
// calls hit NvVIC/CMA at once — the same reason startup opens them 3 s apart.
// Spins with try_lock so the waiting thread keeps its heartbeat alive.
static std::mutex g_openMtx;

static void touch(CameraCtx& ctx) { ctx.heartbeat_ms = nowMs(); }

static bool lockOpen(CameraCtx& ctx)   // false on shutdown
{
    while (!g_exit)
    {
        if (g_openMtx.try_lock()) return true;
        touch(ctx);
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    return false;
}

// ─────────────────────────────────────────────────────────────
// Open a single camera and enable streaming
// Returns false on failure.
// ─────────────────────────────────────────────────────────────
static bool openAndStream(CameraCtx& ctx)
{
    sl::InitParameters ip;
    ip.camera_resolution  = RESOLUTION;
    ip.camera_fps         = CAMERA_FPS;
    ip.depth_mode         = sl::DEPTH_MODE::NONE;   // no depth on sender — saves compute
    ip.sdk_verbose        = false;
    // grab() returns an error instead of blocking while the SDK recovers a
    // camera in the background — lets our reconnect loop stay responsive
    // when NvVIC/CMA pressure knocks a camera offline.
    ip.async_grab_camera_recovery = true;
    ip.input.setFromSerialNumber(ctx.serial_number);

    sl::ERROR_CODE ec = ctx.zed.open(ip);
    if (ec != sl::ERROR_CODE::SUCCESS)
    {
        log("CAM[" + std::to_string(ctx.index) + "] SN:" + std::to_string(ctx.serial_number)
            + " open failed: " + sl::toString(ec).c_str());
        return false;
    }

    auto info = ctx.zed.getCameraInformation();
    log("CAM[" + std::to_string(ctx.index) + "] Opened — model:"
        + sl::toString(info.camera_model).c_str()
        + "  SN:" + std::to_string(info.serial_number)
        + "  res:" + std::to_string(info.camera_configuration.resolution.width)
        + "x" + std::to_string(info.camera_configuration.resolution.height));

    sl::StreamingParameters sp;
    sp.codec      = CODEC;
    sp.port       = ctx.port;
    sp.bitrate    = STREAM_BITRATE;
    sp.chunk_size = STREAM_CHUNK;
    sp.gop_size   = -1;  // -1 = auto (SDK picks optimal GOP for latency)
    sp.adaptative_bitrate = false;  // fixed bitrate for predictable bandwidth

    ec = ctx.zed.enableStreaming(sp);
    if (ec != sl::ERROR_CODE::SUCCESS)
    {
        log("CAM[" + std::to_string(ctx.index) + "] enableStreaming failed: " + sl::toString(ec).c_str());
        ctx.zed.close();
        return false;
    }

    log("CAM[" + std::to_string(ctx.index) + "] Streaming on port " + std::to_string(ctx.port)
        + "  codec:H265  bitrate:" + std::to_string(STREAM_BITRATE) + "kbps");
    return true;
}

// ─────────────────────────────────────────────────────────────
// Tear a camera down (safe to call on an already-closed camera)
// ─────────────────────────────────────────────────────────────
static void closeCamera(CameraCtx& ctx)
{
    ctx.zed.disableStreaming();
    ctx.zed.close();
}

// ─────────────────────────────────────────────────────────────
// Open a camera, retrying a few times. Used at startup and by the
// grab loop when a camera has to be rebuilt after dropping off.
// ─────────────────────────────────────────────────────────────
static bool openWithRetry(CameraCtx& ctx, int max_attempts, int delay_s)
{
    for (int attempt = 1; attempt <= max_attempts && !g_exit; ++attempt)
    {
        sdNotify("WATCHDOG=1");  // startup can be slow — keep systemd informed
        if (attempt > 1)
        {
            log("CAM[" + std::to_string(ctx.index) + "] open retry "
                + std::to_string(attempt) + "/" + std::to_string(max_attempts));
            std::this_thread::sleep_for(std::chrono::seconds(delay_s));
        }
        if (openAndStream(ctx))
            return true;
        closeCamera(ctx);  // clean slate before the next attempt
    }
    return false;
}

// ─────────────────────────────────────────────────────────────
// Per-camera grab loop (runs in its own thread)
// ─────────────────────────────────────────────────────────────
static void grabLoop(CameraCtx& ctx)
{
    ctx.running = true;
    touch(ctx);
    sl::RuntimeParameters rtp;
    rtp.enable_depth     = false;
    rtp.enable_fill_mode = false;

    auto error_since = std::chrono::steady_clock::time_point{};  // when the current error streak began

    // Close + reopen the camera with exponential backoff until it is back
    // (or shutdown). Heartbeats keep flowing so the hang watchdog only fires
    // if open() itself blocks.
    auto reconnect = [&](const std::string& reason)
    {
        ctx.reconnecting = true;
        emitEvent(ctx, "reconnecting", reason);
        closeCamera(ctx);

        int backoff_ms = RECONNECT_BACKOFF_MS;
        while (!g_exit)
        {
            touch(ctx);
            std::this_thread::sleep_for(std::chrono::milliseconds(backoff_ms));
            if (!lockOpen(ctx)) return;
            touch(ctx);
            bool ok = openAndStream(ctx);
            if (ok)
            {
                // Let NvVIC/CMA settle before another camera may open
                for (int i = 0; i < OPEN_SETTLE_S * 10 && !g_exit; ++i)
                {
                    touch(ctx);
                    std::this_thread::sleep_for(std::chrono::milliseconds(100));
                }
            }
            g_openMtx.unlock();

            if (ok)
            {
                ++ctx.reconnects;
                error_since = {};
                ctx.restart_requested = false;   // a request made meanwhile is now satisfied
                ctx.reconnecting = false;
                log("CAM[" + std::to_string(ctx.index) + "] Reconnected (reconnect count now "
                    + std::to_string(ctx.reconnects.load()) + ")");
                emitEvent(ctx, "reconnected");
                return;
            }
            closeCamera(ctx);
            emitEvent(ctx, "reconnect_failed", "retrying in " + std::to_string(std::min(backoff_ms * 2, RECONNECT_BACKOFF_MAX_MS)) + " ms");
            backoff_ms = std::min(backoff_ms * 2, RECONNECT_BACKOFF_MAX_MS);
        }
    };

    // Camera that failed at startup — keep trying in the background
    if (!ctx.opened)
    {
        log("CAM[" + std::to_string(ctx.index) + "] not open — retrying in background");
        reconnect("not open at startup");
    }

    while (!g_exit)
    {
        touch(ctx);

        if (ctx.restart_requested.exchange(false))
        {
            ++ctx.manual_restarts;
            log("CAM[" + std::to_string(ctx.index) + "] Manual restart requested via API");
            reconnect("manual restart");
            continue;
        }

        sl::ERROR_CODE ec = ctx.zed.grab(rtp);

        if (ec == sl::ERROR_CODE::SUCCESS)
        {
            ++ctx.frames_grabbed;
            if (error_since != std::chrono::steady_clock::time_point{})
            {
                log("CAM[" + std::to_string(ctx.index) + "] Recovered");
                emitEvent(ctx, "recovered");
                error_since = {};
            }
            continue;
        }

        if (ec == sl::ERROR_CODE::END_OF_SVOFILE_REACHED)
            break;

        ++ctx.frames_dropped;

        auto now = std::chrono::steady_clock::now();
        if (error_since == std::chrono::steady_clock::time_point{})
        {
            error_since = now;
            emitEvent(ctx, "grab_error", sl::toString(ec).c_str());
        }

        // Give the SDK's own background recovery a grace period before we
        // force a full teardown/reopen of the camera.
        if (std::chrono::duration_cast<std::chrono::seconds>(now - error_since).count() < GRAB_ERROR_GRACE_S)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
            continue;
        }

        // Camera is considered lost — tear it down and rebuild it in place
        log("CAM[" + std::to_string(ctx.index) + "] LOST ("
            + sl::toString(ec).c_str() + ") — SDK recovery failed for "
            + std::to_string(GRAB_ERROR_GRACE_S) + "s, reconnecting");
        reconnect(std::string("lost: ") + sl::toString(ec).c_str());
    }

    log("CAM[" + std::to_string(ctx.index) + "] Stopping — grabbed:"
        + std::to_string(ctx.frames_grabbed.load())
        + " dropped:" + std::to_string(ctx.frames_dropped.load())
        + " reconnects:" + std::to_string(ctx.reconnects.load()));

    closeCamera(ctx);
    ctx.running = false;
}

// ─────────────────────────────────────────────────────────────
// Status printer (runs in main thread)
// ─────────────────────────────────────────────────────────────
static void printStatus(const std::vector<std::unique_ptr<CameraCtx>>& cameras)
{
    std::ostringstream ss;
    ss << "STATUS |";
    for (const auto& c : cameras)
    {
        ss << " CAM" << c->index
           << "(port=" << c->port
           << " frames=" << c->frames_grabbed.load()
           << " dropped=" << c->frames_dropped.load()
           << " reconnects=" << c->reconnects.load()
           << " fps=" << std::fixed << std::setprecision(1) << c->fps.load()
           << (c->reconnecting ? " [RECONNECTING]" : "")
           << ") |";
    }
    log(ss.str());
}

// ─────────────────────────────────────────────────────────────
// Status document for the control API
// ─────────────────────────────────────────────────────────────
static long readCmaFreeKb()
{
    std::ifstream f("/proc/meminfo");
    std::string key;
    long val = -1;
    while (f >> key)
    {
        if (key == "CmaFree:") { f >> val; return val; }
        f.ignore(256, '\n');
    }
    return -1;
}

static nlohmann::json statusJson(const std::vector<std::unique_ptr<CameraCtx>>& cameras,
                                 std::chrono::steady_clock::time_point started)
{
    nlohmann::json cams = nlohmann::json::array();
    for (const auto& c : cameras)
    {
        cams.push_back({
            {"index",           c->index},
            {"serial",          c->serial_number},
            {"port",            c->port},
            {"state",           c->reconnecting ? "reconnecting"
                              : c->restart_requested ? "restart_pending" : "streaming"},
            {"fps",             c->fps.load()},
            {"frames",          c->frames_grabbed.load()},
            {"dropped",         c->frames_dropped.load()},
            {"reconnects",      c->reconnects.load()},
            {"manual_restarts", c->manual_restarts.load()},
        });
    }
    return {
        {"uptime_s",    std::chrono::duration_cast<std::chrono::seconds>(
                            std::chrono::steady_clock::now() - started).count()},
        {"cma_free_kb", readCmaFreeKb()},
        {"cameras",     cams},
    };
}

// ─────────────────────────────────────────────────────────────
// main
// ─────────────────────────────────────────────────────────────
int main(int argc, char** argv)
{
    std::signal(SIGINT,  sigHandler);
    std::signal(SIGTERM, sigHandler);

    log("=== ZED Multi-Camera Network Streamer (Sender) ===");
    const auto started = std::chrono::steady_clock::now();

    // ── Discover cameras ──────────────────────────────────────
    auto dev_list = sl::Camera::getDeviceList();
    if (dev_list.empty())
    {
        log("ERROR: No ZED cameras detected. Check USB/PCIe connections.");
        return EXIT_FAILURE;
    }

    log("Detected " + std::to_string(dev_list.size()) + " camera(s):");
    for (const auto& d : dev_list)
    {
        std::string state_str = (d.camera_state == sl::CAMERA_STATE::AVAILABLE) ? "available" : "not available";
        log("  ID:" + std::to_string(d.id)
            + "  SN:" + std::to_string(d.serial_number)
            + "  model:" + sl::toString(d.camera_model).c_str()
            + "  state:" + state_str);
    }

    // ── Allow optional command-line overrides ─────────────────
    // Usage:  ./zed_sender [base_port] [fps] [bitrate_kbps]
    int base_port   = BASE_PORT;
    int fps         = CAMERA_FPS;
    int bitrate     = STREAM_BITRATE;

    if (argc >= 2) base_port = std::stoi(argv[1]);
    if (argc >= 3) fps       = std::stoi(argv[2]);
    if (argc >= 4) bitrate   = std::stoi(argv[3]);

    log("Config — base_port:" + std::to_string(base_port)
        + "  fps:" + std::to_string(fps)
        + "  bitrate:" + std::to_string(bitrate) + "kbps");

    // ── Open all cameras and start streaming ──────────────────
    std::vector<std::unique_ptr<CameraCtx>> cameras;

    for (int i = 0; i < static_cast<int>(dev_list.size()); ++i)
    {
        if (dev_list[i].camera_state != sl::CAMERA_STATE::AVAILABLE)
        {
            // Don't skip — at boot a camera is often still "not available" for a
            // few seconds while the GMSL link trains. openWithRetry() will keep
            // trying; it only truly gives up if the camera stays unavailable.
            log("SN:" + std::to_string(dev_list[i].serial_number)
                + " not available yet — will retry");
        }

        auto ctx = std::make_unique<CameraCtx>();
        ctx->index         = i;
        ctx->serial_number = dev_list[i].serial_number;
        ctx->port          = base_port + 2 * i;   // each stream needs 2 consecutive ports

        ctx->opened = openWithRetry(*ctx, OPEN_MAX_ATTEMPTS, OPEN_RETRY_DELAY_S);
        if (ctx->opened)
        {
            // Give Jetson NvVIC/CMA allocator time to settle before hitting it again
            std::this_thread::sleep_for(std::chrono::seconds(3));
        }
        else
        {
            // Keep it: its grab thread keeps retrying, so it joins as soon as it comes back
            log("CAM[" + std::to_string(i) + "] SN:" + std::to_string(ctx->serial_number)
                + " not open after " + std::to_string(OPEN_MAX_ATTEMPTS)
                + " attempts — starting without it, will keep retrying");
        }
        cameras.push_back(std::move(ctx));
        sdNotify("WATCHDOG=1");
    }

    bool any_open = std::any_of(cameras.begin(), cameras.end(),
                                [](const auto& c) { return c->opened; });
    if (!any_open)
    {
        log("ERROR: Failed to open any camera. Exiting.");
        return EXIT_FAILURE;
    }

    log(std::to_string(cameras.size()) + " camera(s) streaming. Press Ctrl+C to stop.");
    log("Receiver command examples:");
    for (const auto& c : cameras)
    {
        if (!c->opened) continue;
        log("  Camera " + std::to_string(c->index) + ": ./zed_receiver <this-host-ip>:" + std::to_string(c->port));
    }

    // ── Remote control API ───────────────────────────────────
    int api_port = DEFAULT_API_PORT;
    if (const char* e = std::getenv("ZED_API_PORT")) api_port = std::atoi(e);
    std::string api_token = std::getenv("ZED_API_TOKEN") ? std::getenv("ZED_API_TOKEN") : "";

    ControlApiHooks hooks;
    hooks.log    = [](const std::string& m) { log(m); };
    hooks.status = [&cameras, started] { return statusJson(cameras, started); };
    hooks.restartCamera = [&cameras](int idx) {
        bool found = false;
        for (auto& c : cameras)
        {
            if (idx >= 0 && c->index != idx) continue;
            c->restart_requested = true;
            emitEvent(*c, "restart_requested");
            found = true;
        }
        if (found)
            log(std::string("API: restart requested for ")
                + (idx < 0 ? "all cameras" : "CAM[" + std::to_string(idx) + "]"));
        return found;
    };
    hooks.restartProcess = [] {
        log("API: process restart requested — exiting (systemd restarts the service)");
        g_restart_process = true;
        g_exit = true;
    };

    std::unique_ptr<ControlApi> api;
    if (api_port > 0)
    {
        api = std::make_unique<ControlApi>(api_port, api_token, hooks);
        if (api->start())
        {
            g_api = api.get();
            log("Control API on port " + std::to_string(api_port)
                + "  (HTTP /api/..., WebSocket /ws)"
                + (api_token.empty() ? "  — WARNING: no ZED_API_TOKEN set, anyone on the network can restart cameras" : "  — token required"));
        }
        else
            api.reset();   // keep streaming without it
    }

    // ── Spawn grab threads ────────────────────────────────────
    for (auto& c : cameras)
    {
        touch(*c);   // arm the hang watchdog before the thread starts
        c->thread = std::thread(grabLoop, std::ref(*c));
    }

    // ── Main loop: status every 5 s + hang watchdog ──────────
    sdNotify("READY=1");
    auto last_status = std::chrono::steady_clock::now();
    while (!g_exit)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(200));

        // Hang watchdog: a grab thread that hasn't moved in HANG_TIMEOUT_S is
        // blocked inside the SDK. Exit non-zero; systemd restarts the service.
        bool all_alive = true;
        for (const auto& c : cameras)
        {
            int64_t idle_ms = nowMs() - c->heartbeat_ms.load();
            if (idle_ms > HANG_TIMEOUT_S * 1000LL)
            {
                log("FATAL: CAM[" + std::to_string(c->index) + "] thread stuck for "
                    + std::to_string(idle_ms / 1000) + "s — restarting process");
                all_alive = false;
            }
        }
        if (!all_alive)
        {
            if (g_api) g_api->publish("event", {{"event", "process_stuck"}});
            printStatus(cameras);
            std::cout.flush();
            std::_Exit(3);   // threads are blocked in the SDK: don't try to join them
        }
        sdNotify("WATCHDOG=1");

        auto now = std::chrono::steady_clock::now();
        auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_status).count();
        if (elapsed_ms >= 5000)
        {
            for (auto& c : cameras)
            {
                uint64_t f = c->frames_grabbed.load();
                c->fps = static_cast<float>((f - c->last_frames) * 1000.0 / elapsed_ms);
                c->last_frames = f;
            }
            printStatus(cameras);
            if (g_api) g_api->publish("status", statusJson(cameras, started));
            last_status = now;
        }
    }

    // ── Shutdown ──────────────────────────────────────────────
    log("Shutdown requested — waiting for threads...");
    for (auto& c : cameras)
        if (c->thread.joinable())
            c->thread.join();

    g_api = nullptr;
    if (api) api->stop();

    if (g_restart_process)
    {
        log("All cameras stopped — exiting for restart requested via API.");
        return 75;   // any exit restarts under Restart=always; distinct code for the logs
    }
    log("All cameras stopped. Goodbye.");
    return EXIT_SUCCESS;
}
