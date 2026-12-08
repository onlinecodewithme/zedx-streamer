///////////////////////////////////////////////////////////////////////////
//
// ZED → RTSP Bridge
// Receives ZED SDK streams and re-publishes them as standard RTSP/H.264.
//
// Usage:
//   zed_rtsp_bridge [OPTIONS] <sender-ip:port> [sender-ip:port ...]
//
// Options:
//   --rtsp-port <port>    RTSP server port        (default: 8554)
//   --bitrate   <kbps>    H.264 encode bitrate    (default: 4000)
//   --fps       <n>       Target framerate         (default: 30)
//
// RTSP URLs (one per camera, zero-indexed):
//   rtsp://<this-host>:8554/cam0
//   rtsp://<this-host>:8554/cam1
//   ...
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
#include <memory>
#include <cstring>
#include <algorithm>
#include <cstdlib>
#include <cstddef>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include <sl/Camera.hpp>

#include <gst/gst.h>
#include <gst/rtsp-server/rtsp-server.h>
#include <gst/app/gstappsrc.h>

// ─────────────────────────────────────────────────────────────
// Defaults
// ─────────────────────────────────────────────────────────────
static int    g_rtsp_port   = 8554;
static int    g_bitrate     = 4000;   // kbps
static int    g_fps         = 30;

// Resilience tuning — startup retry + per-stream auto-reconnect
static constexpr int OPEN_MAX_ATTEMPTS        = 5;     // startup connect attempts per stream
static constexpr int OPEN_RETRY_DELAY_S       = 3;     // wait between startup attempts
static constexpr int GRAB_ERROR_GRACE_S       = 10;    // let the SDK self-recover this long before we drop and re-open the stream
static constexpr int RECONNECT_BACKOFF_MS     = 500;   // first wait before a reconnect attempt
static constexpr int RECONNECT_BACKOFF_MAX_MS = 8000;  // cap for exponential backoff
static constexpr int HANG_TIMEOUT_S           = 45;    // grab thread stuck this long → restart process

// ─────────────────────────────────────────────────────────────
// Global shutdown
// ─────────────────────────────────────────────────────────────
static std::atomic<bool> g_exit{false};
static GMainLoop*        g_loop = nullptr;

static void sigHandler(int)
{
    if (g_exit) _exit(1);   // second signal while shutdown is stuck → leave now
    g_exit = true;
    if (g_loop) g_main_loop_quit(g_loop);
}

// Minimal sd_notify() (watchdog keep-alive) without libsystemd.
static void sdNotify(const char* msg)
{
    const char* path = std::getenv("NOTIFY_SOCKET");
    if (!path || !*path) return;
    sockaddr_un addr{};
    addr.sun_family = AF_UNIX;
    size_t len = std::strlen(path);
    if (len >= sizeof(addr.sun_path)) return;
    std::memcpy(addr.sun_path, path, len);
    if (addr.sun_path[0] == '@') addr.sun_path[0] = '\0';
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
// Logging
// ─────────────────────────────────────────────────────────────
static std::mutex g_logMtx;
static void log(const std::string& msg)
{
    auto now = std::chrono::system_clock::now();
    auto tt  = std::chrono::system_clock::to_time_t(now);
    std::lock_guard<std::mutex> lk(g_logMtx);
    std::cout << "[" << std::put_time(std::localtime(&tt), "%H:%M:%S") << "] " << msg << "\n";
    std::cout.flush();
}

// ─────────────────────────────────────────────────────────────
// Per-camera context
// ─────────────────────────────────────────────────────────────
struct CameraStream
{
    int          index{0};
    std::string  sender_ip;
    int          sender_port{0};
    std::string  mount_point;      // "/cam0"

    // ZED
    sl::Camera   zed;
    std::thread  grab_thread;
    int          width{0};
    int          height{0};
    uint64_t     frames_grabbed{0};
    uint64_t     frames_pushed{0};
    std::atomic<uint64_t> reconnects{0};
    std::atomic<bool>     reconnecting{false};
    bool                  connected{false};      // stream open when the grab thread starts
    std::atomic<int64_t>  heartbeat_ms{0};       // last time the grab thread made progress

    // GStreamer push synchronisation
    std::mutex       gst_mtx;
    GstElement*      appsrc{nullptr};   // protected by gst_mtx
    GstClockTime     pts{0};
    int              caps_w{0};         // resolution the appsrc caps were set for (0 = not yet)
    int              caps_h{0};
};

static void touch(CameraStream& cam) { cam.heartbeat_ms = nowMs(); }

// Set appsrc caps to the stream's current resolution. Done from the grab
// thread on the first frame, so a camera that connects late (or comes back
// at a different resolution) still gets correct caps. Caller holds gst_mtx.
static void ensureCaps(CameraStream& cam)
{
    if (!cam.appsrc || (cam.caps_w == cam.width && cam.caps_h == cam.height)) return;
    GstCaps* caps = gst_caps_new_simple("video/x-raw",
        "format",    G_TYPE_STRING,   "BGRA",
        "width",     G_TYPE_INT,      cam.width,
        "height",    G_TYPE_INT,      cam.height,
        "framerate", GST_TYPE_FRACTION, g_fps, 1,
        nullptr);
    gst_app_src_set_caps(GST_APP_SRC(cam.appsrc), caps);
    gst_caps_unref(caps);
    cam.caps_w = cam.width;
    cam.caps_h = cam.height;
}

// ─────────────────────────────────────────────────────────────
// Detect best available H.264 encoder element
// ─────────────────────────────────────────────────────────────
static std::string detectEncoder()
{
    // Prefer NVIDIA hardware encoder (desktop GPU)
    const char* candidates[] = {
        "nvh264enc",          // gst-plugins-bad / nvcodec (desktop NVIDIA)
        "nvv4l2h264enc",      // Jetson V4L2 hardware encoder
    };
    for (auto name : candidates)
    {
        GstElementFactory* f = gst_element_factory_find(name);
        if (f) { gst_object_unref(f); return name; }
    }
    // Fallback: software encoder
    GstElementFactory* f = gst_element_factory_find("x264enc");
    if (f) { gst_object_unref(f); return "x264enc"; }

    return "";
}

// Build the encoder fragment of the pipeline string
static std::string encoderPipeline(const std::string& encoder, int bitrate_kbps)
{
    if (encoder == "nvh264enc")
        return "nvh264enc preset=low-latency-hq bitrate=" + std::to_string(bitrate_kbps)
               + " rc-mode=cbr";
    if (encoder == "nvv4l2h264enc")
        return "nvv4l2h264enc bitrate=" + std::to_string(bitrate_kbps * 1000)
               + " preset-level=UltraFastPreset control-rate=constant_bitrate";
    // x264enc (software fallback)
    return "x264enc tune=zerolatency speed-preset=ultrafast bitrate=" + std::to_string(bitrate_kbps);
}

// ─────────────────────────────────────────────────────────────
// Open (or re-open) the ZED network stream for one camera.
// Used both at startup and by the grab loop after a stream drop.
// ─────────────────────────────────────────────────────────────
static bool openStream(CameraStream& cam)
{
    sl::InitParameters ip_params;
    ip_params.input.setFromStream(cam.sender_ip.c_str(),
                                  static_cast<unsigned short>(cam.sender_port));
    ip_params.depth_mode  = sl::DEPTH_MODE::NONE;  // no depth needed for re-streaming
    ip_params.sdk_verbose = false;
    ip_params.async_grab_camera_recovery = true;   // grab() reports errors instead of blocking during recovery

    sl::ERROR_CODE ec = cam.zed.open(ip_params);
    if (ec != sl::ERROR_CODE::SUCCESS)
    {
        log("CAM[" + std::to_string(cam.index) + "] open failed: "
            + std::string(sl::toString(ec).c_str()));
        return false;
    }

    auto info = cam.zed.getCameraInformation();
    cam.width  = info.camera_configuration.resolution.width;
    cam.height = info.camera_configuration.resolution.height;
    return true;
}

// ─────────────────────────────────────────────────────────────
// ZED grab loop — runs in a dedicated thread per camera
// ─────────────────────────────────────────────────────────────
static void grabLoop(CameraStream& cam)
{
    sl::RuntimeParameters rtp;
    rtp.enable_depth     = false;
    rtp.enable_fill_mode = false;

    sl::Mat left_image;
    auto error_since = std::chrono::steady_clock::time_point{};

    log("CAM[" + std::to_string(cam.index) + "] Grab loop started");
    touch(cam);

    // Drop the stream and reopen it with exponential backoff until it is back
    // (or shutdown). Heartbeats keep flowing so the hang watchdog only fires
    // if open() itself blocks.
    auto reconnect = [&]()
    {
        cam.reconnecting = true;
        cam.zed.close();

        int backoff_ms = RECONNECT_BACKOFF_MS;
        while (!g_exit)
        {
            touch(cam);
            std::this_thread::sleep_for(std::chrono::milliseconds(backoff_ms));
            touch(cam);
            if (openStream(cam))
            {
                ++cam.reconnects;
                error_since = {};
                cam.reconnecting = false;
                log("CAM[" + std::to_string(cam.index) + "] Reconnected — "
                    + std::to_string(cam.width) + "x" + std::to_string(cam.height));
                return;
            }
            cam.zed.close();
            backoff_ms = std::min(backoff_ms * 2, RECONNECT_BACKOFF_MAX_MS);
        }
    };

    // Sender wasn't reachable at startup — keep trying in the background
    if (!cam.connected)
    {
        log("CAM[" + std::to_string(cam.index) + "] not connected — retrying in background");
        reconnect();
    }

    while (!g_exit)
    {
        touch(cam);
        sl::ERROR_CODE ec = cam.zed.grab(rtp);

        if (ec == sl::ERROR_CODE::SUCCESS)
        {
            if (error_since != std::chrono::steady_clock::time_point{})
            {
                log("CAM[" + std::to_string(cam.index) + "] Recovered");
                error_since = {};
            }

            cam.zed.retrieveImage(left_image, sl::VIEW::LEFT, sl::MEM::CPU);
            ++cam.frames_grabbed;

            // Push frame to GStreamer (if a client is connected)
            std::lock_guard<std::mutex> lk(cam.gst_mtx);
            if (cam.appsrc)
            {
                ensureCaps(cam);
                int data_size = cam.width * cam.height * 4;  // BGRA
                auto* src_ptr = left_image.getPtr<sl::uchar1>();

                GstBuffer* buffer = gst_buffer_new_allocate(nullptr, data_size, nullptr);
                GstMapInfo map;
                gst_buffer_map(buffer, &map, GST_MAP_WRITE);
                std::memcpy(map.data, src_ptr, data_size);
                gst_buffer_unmap(buffer, &map);

                GST_BUFFER_PTS(buffer)      = cam.pts;
                GST_BUFFER_DURATION(buffer)  = gst_util_uint64_scale_int(1, GST_SECOND, g_fps);
                cam.pts += GST_BUFFER_DURATION(buffer);

                GstFlowReturn ret = gst_app_src_push_buffer(GST_APP_SRC(cam.appsrc), buffer);
                // gst_app_src_push_buffer takes ownership of buffer — no unref needed
                if (ret == GST_FLOW_OK)
                    ++cam.frames_pushed;
            }
            continue;
        }

        if (ec == sl::ERROR_CODE::END_OF_SVOFILE_REACHED)
            break;

        auto now = std::chrono::steady_clock::now();
        if (error_since == std::chrono::steady_clock::time_point{})
            error_since = now;

        if (std::chrono::duration_cast<std::chrono::seconds>(now - error_since).count() < GRAB_ERROR_GRACE_S)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
            continue;
        }

        // Stream is considered lost — drop it and reconnect to the sender
        log("CAM[" + std::to_string(cam.index) + "] STREAM LOST ("
            + std::string(sl::toString(ec).c_str()) + ") — no frames for "
            + std::to_string(GRAB_ERROR_GRACE_S) + "s, reconnecting to "
            + cam.sender_ip + ":" + std::to_string(cam.sender_port));
        reconnect();
    }

    log("CAM[" + std::to_string(cam.index) + "] Grab loop ended — grabbed:"
        + std::to_string(cam.frames_grabbed) + " pushed:" + std::to_string(cam.frames_pushed)
        + " reconnects:" + std::to_string(cam.reconnects.load()));
}

// ─────────────────────────────────────────────────────────────
// GStreamer RTSP callbacks
// ─────────────────────────────────────────────────────────────

// Called when the shared media pipeline is destroyed (all clients disconnected)
static void onMediaUnprepared(GstRTSPMedia* /*media*/, CameraStream* cam)
{
    std::lock_guard<std::mutex> lk(cam->gst_mtx);
    if (cam->appsrc)
    {
        gst_object_unref(cam->appsrc);
        cam->appsrc = nullptr;
    }
    cam->pts = 0;
    log("CAM[" + std::to_string(cam->index) + "] RTSP pipeline unprepared (no clients)");
}

// Called when the shared media pipeline is created (first client connects)
static void onMediaConfigure(GstRTSPMediaFactory* /*factory*/,
                             GstRTSPMedia* media,
                             CameraStream* cam)
{
    GstElement* element = gst_rtsp_media_get_element(media);
    GstElement* appsrc  = gst_bin_get_by_name_recurse_up(GST_BIN(element), "src");

    if (!appsrc)
    {
        log("CAM[" + std::to_string(cam->index) + "] ERROR: could not find appsrc in pipeline");
        gst_object_unref(element);
        return;
    }

    // Caps are set by the grab thread before the first push (ensureCaps), so
    // a camera that isn't connected yet can still have a client waiting on it.
    g_object_set(G_OBJECT(appsrc),
        "is-live",       TRUE,
        "format",        GST_FORMAT_TIME,
        "do-timestamp",  FALSE,
        nullptr);

    {
        std::lock_guard<std::mutex> lk(cam->gst_mtx);
        cam->appsrc = appsrc;   // grab loop will start pushing
        cam->pts    = 0;
        cam->caps_w = cam->caps_h = 0;
    }

    // Listen for pipeline teardown
    g_signal_connect(media, "unprepared", G_CALLBACK(onMediaUnprepared), cam);

    gst_object_unref(element);

    log("CAM[" + std::to_string(cam->index) + "] RTSP pipeline prepared — clients can connect");
}

// ─────────────────────────────────────────────────────────────
// Helpers
// ─────────────────────────────────────────────────────────────
static bool parseEndpoint(const std::string& s, std::string& ip, int& port)
{
    auto pos = s.rfind(':');
    if (pos == std::string::npos || pos == 0 || pos == s.size() - 1) return false;
    ip   = s.substr(0, pos);
    port = std::stoi(s.substr(pos + 1));
    return true;
}

static void printUsage(const char* prog)
{
    std::cout << "Usage: " << prog << " [OPTIONS] <ip:port> [ip:port ...]\n"
              << "\nReceives ZED SDK camera streams and re-publishes as standard RTSP/H.264.\n"
              << "\nOptions:\n"
              << "  --rtsp-port <port>   RTSP server port        (default: 8554)\n"
              << "  --bitrate   <kbps>   H.264 encode bitrate    (default: 4000)\n"
              << "  --fps       <n>      Target framerate         (default: 30)\n"
              << "  --help               Show this help\n"
              << "\nExample:\n"
              << "  " << prog << " 192.168.1.110:30000 192.168.1.110:30002\n"
              << "\nRTSP URLs (after launch):\n"
              << "  rtsp://<this-host>:8554/cam0\n"
              << "  rtsp://<this-host>:8554/cam1\n";
}

// ─────────────────────────────────────────────────────────────
// Status printer (periodic from GLib timeout)
// ─────────────────────────────────────────────────────────────
struct StatusCtx { std::vector<std::unique_ptr<CameraStream>>* cameras; };

static gboolean onStatusTimeout(gpointer data)
{
    if (g_exit) return FALSE;
    auto* cameras = static_cast<std::vector<std::unique_ptr<CameraStream>>*>(data);
    std::ostringstream ss;
    ss << "STATUS |";
    for (const auto& c : *cameras)
    {
        bool has_client;
        { std::lock_guard<std::mutex> lk(c->gst_mtx); has_client = (c->appsrc != nullptr); }
        ss << " CAM" << c->index
           << "(grabbed=" << c->frames_grabbed
           << " pushed=" << c->frames_pushed
           << " reconnects=" << c->reconnects.load()
           << (c->reconnecting ? " [RECONNECTING]" : "")
           << " clients=" << (has_client ? "yes" : "no") << ") |";
    }
    log(ss.str());
    return TRUE;  // keep firing
}

// ─────────────────────────────────────────────────────────────
// Hang watchdog (periodic from GLib timeout)
// ─────────────────────────────────────────────────────────────
static gboolean onWatchdogTimeout(gpointer data)
{
    if (g_exit) return FALSE;
    auto* cameras = static_cast<std::vector<std::unique_ptr<CameraStream>>*>(data);
    for (const auto& c : *cameras)
    {
        int64_t idle_ms = nowMs() - c->heartbeat_ms.load();
        if (idle_ms > HANG_TIMEOUT_S * 1000LL)
        {
            log("FATAL: CAM[" + std::to_string(c->index) + "] thread stuck for "
                + std::to_string(idle_ms / 1000) + "s — restarting process");
            std::cout.flush();
            std::_Exit(3);   // thread blocked in the SDK: can't join it safely
        }
    }
    sdNotify("WATCHDOG=1");
    return TRUE;
}

// ─────────────────────────────────────────────────────────────
// main
// ─────────────────────────────────────────────────────────────
int main(int argc, char** argv)
{
    std::signal(SIGINT,  sigHandler);
    std::signal(SIGTERM, sigHandler);

    // ── Parse arguments ───────────────────────────────────────
    std::vector<std::string> endpoints;
    for (int i = 1; i < argc; ++i)
    {
        std::string arg = argv[i];
        if (arg == "--help" || arg == "-h") { printUsage(argv[0]); return 0; }
        else if (arg == "--rtsp-port" && i + 1 < argc) { g_rtsp_port = std::stoi(argv[++i]); }
        else if (arg == "--bitrate"   && i + 1 < argc) { g_bitrate   = std::stoi(argv[++i]); }
        else if (arg == "--fps"       && i + 1 < argc) { g_fps       = std::stoi(argv[++i]); }
        else if (arg[0] != '-') { endpoints.push_back(arg); }
        else { std::cerr << "Unknown option: " << arg << "\n"; printUsage(argv[0]); return 1; }
    }

    if (endpoints.empty())
    {
        std::cerr << "Error: no ZED sender endpoints specified.\n\n";
        printUsage(argv[0]);
        return 1;
    }

    // ── Initialise GStreamer ──────────────────────────────────
    gst_init(&argc, &argv);

    log("=== ZED → RTSP Bridge ===");

    // Detect encoder
    std::string encoder = detectEncoder();
    if (encoder.empty())
    {
        log("ERROR: No H.264 encoder found. Install gstreamer1.0-plugins-ugly (x264enc) "
            "or gstreamer1.0-plugins-bad (nvh264enc).");
        return 1;
    }
    log("Encoder: " + encoder);
    std::string enc_pipeline = encoderPipeline(encoder, g_bitrate);

    // ── Open ZED streams ─────────────────────────────────────
    std::vector<std::unique_ptr<CameraStream>> cameras;

    for (int i = 0; i < static_cast<int>(endpoints.size()); ++i)
    {
        std::string ip;
        int port;
        if (!parseEndpoint(endpoints[i], ip, port))
        {
            log("ERROR: Invalid endpoint format '" + endpoints[i] + "' — expected ip:port");
            continue;
        }

        auto cam = std::make_unique<CameraStream>();
        cam->index       = i;
        cam->sender_ip   = ip;
        cam->sender_port = port;
        cam->mount_point = "/cam" + std::to_string(i);

        log("CAM[" + std::to_string(i) + "] Connecting to " + ip + ":" + std::to_string(port) + " ...");

        bool connected = false;
        for (int attempt = 1; attempt <= OPEN_MAX_ATTEMPTS && !connected && !g_exit; ++attempt)
        {
            sdNotify("WATCHDOG=1");
            if (attempt > 1)
            {
                log("CAM[" + std::to_string(i) + "] connect retry "
                    + std::to_string(attempt) + "/" + std::to_string(OPEN_MAX_ATTEMPTS));
                std::this_thread::sleep_for(std::chrono::seconds(OPEN_RETRY_DELAY_S));
            }
            connected = openStream(*cam);
            if (!connected) cam->zed.close();
        }

        cam->connected = connected;
        if (connected)
            log("CAM[" + std::to_string(i) + "] Connected — "
                + std::to_string(cam->width) + "x" + std::to_string(cam->height)
                + "  mount:" + cam->mount_point);
        else
            // Keep the mount: the grab thread keeps retrying and the stream
            // appears on its URL as soon as the sender is reachable.
            log("CAM[" + std::to_string(i) + "] not connected after "
                + std::to_string(OPEN_MAX_ATTEMPTS) + " attempts — will keep retrying in background");

        cameras.push_back(std::move(cam));
    }

    bool any_connected = std::any_of(cameras.begin(), cameras.end(),
                                     [](const auto& c) { return c->connected; });
    if (!any_connected)
    {
        log("ERROR: Could not connect to any ZED sender. Exiting.");
        return 1;
    }

    // ── Create RTSP server ───────────────────────────────────
    GstRTSPServer*      server = gst_rtsp_server_new();
    GstRTSPMountPoints* mounts = gst_rtsp_server_get_mount_points(server);

    gst_rtsp_server_set_service(server, std::to_string(g_rtsp_port).c_str());

    for (auto& cam : cameras)
    {
        // Build launch string:  appsrc → videoconvert → encoder → rtph264pay
        std::string launch =
            "( appsrc name=src is-live=true format=time do-timestamp=false "
            "! videoconvert "
            "! video/x-raw,format=I420 "
            "! " + enc_pipeline + " "
            "! video/x-h264,stream-format=byte-stream "
            "! rtph264pay name=pay0 pt=96 config-interval=1 )";

        GstRTSPMediaFactory* factory = gst_rtsp_media_factory_new();
        gst_rtsp_media_factory_set_launch(factory, launch.c_str());
        gst_rtsp_media_factory_set_shared(factory, TRUE);

        g_signal_connect(factory, "media-configure",
                         G_CALLBACK(onMediaConfigure), cam.get());

        gst_rtsp_mount_points_add_factory(mounts, cam->mount_point.c_str(), factory);

        log("CAM[" + std::to_string(cam->index) + "] RTSP mount: "
            + cam->mount_point + "  pipeline: " + enc_pipeline);
    }
    g_object_unref(mounts);

    // Attach server to default GLib main context
    guint server_id = gst_rtsp_server_attach(server, nullptr);
    if (server_id == 0)
    {
        log("ERROR: Failed to attach RTSP server.");
        return 1;
    }

    log("RTSP server listening on port " + std::to_string(g_rtsp_port));
    log("Stream URLs:");
    for (const auto& cam : cameras)
        log("  rtsp://<this-host>:" + std::to_string(g_rtsp_port) + cam->mount_point);

    // ── Start grab threads ───────────────────────────────────
    for (auto& cam : cameras)
    {
        touch(*cam);   // arm the hang watchdog before the thread starts
        cam->grab_thread = std::thread(grabLoop, std::ref(*cam));
    }

    // ── GLib main loop ───────────────────────────────────────
    g_loop = g_main_loop_new(nullptr, FALSE);

    // Periodic status printer (every 10 s)
    g_timeout_add_seconds(10, onStatusTimeout, &cameras);

    // Hang watchdog + systemd keep-alive (every 2 s). Runs on the GLib loop,
    // so a deadlocked main loop also stops the pings and systemd restarts us.
    g_timeout_add_seconds(2, onWatchdogTimeout, &cameras);
    sdNotify("READY=1");

    log(std::to_string(cameras.size()) + " camera(s) bridging. Press Ctrl+C to stop.");
    g_main_loop_run(g_loop);

    // ── Shutdown ─────────────────────────────────────────────
    log("Shutdown requested...");
    g_exit = true;

    for (auto& cam : cameras)
    {
        if (cam->grab_thread.joinable())
            cam->grab_thread.join();
        cam->zed.close();
    }

    g_main_loop_unref(g_loop);
    g_source_remove(server_id);
    g_object_unref(server);

    log("All cameras stopped. Goodbye.");
    return 0;
}
