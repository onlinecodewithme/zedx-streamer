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

// ─────────────────────────────────────────────────────────────
// Global shutdown
// ─────────────────────────────────────────────────────────────
static std::atomic<bool> g_exit{false};
static GMainLoop*        g_loop = nullptr;

static void sigHandler(int)
{
    g_exit = true;
    if (g_loop) g_main_loop_quit(g_loop);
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

    // ZED — connected lazily on the first RTSP client, closed on the last.
    // conn_mtx guards open/close/thread lifecycle; it is distinct from gst_mtx
    // (which guards only `appsrc`) because connect/disconnect must never race
    // with each other even though they touch appsrc too.
    sl::Camera        zed;
    std::mutex        conn_mtx;
    bool              connected{false};
    std::atomic<bool> stop_requested{false};
    std::thread  grab_thread;
    int          width{0};
    int          height{0};
    uint64_t     frames_grabbed{0};
    uint64_t     frames_pushed{0};

    // GStreamer push synchronisation
    std::mutex       gst_mtx;
    GstElement*      appsrc{nullptr};   // protected by gst_mtx
    GstClockTime     pts{0};
};

// ─────────────────────────────────────────────────────────────
// Detect best available H.264 encoder element
// ─────────────────────────────────────────────────────────────

// The element existing isn't enough — nvh264enc/nvv4l2h264enc can be present
// but fail to actually negotiate on this GPU/driver combo (e.g. a very new
// GPU whose NVENC generation the installed nvcodec plugin doesn't recognize).
// Run a tiny real pipeline through PAUSED and watch the bus for an error to
// confirm the encoder actually works before trusting it.
static bool encoderWorks(const std::string& name)
{
    std::string desc = "videotestsrc num-buffers=1 ! video/x-raw,format=I420,width=64,height=64 "
                        "! " + name + " ! fakesink";
    GError* err = nullptr;
    GstElement* pipeline = gst_parse_launch(desc.c_str(), &err);
    if (!pipeline || err)
    {
        if (err) g_error_free(err);
        if (pipeline) gst_object_unref(pipeline);
        return false;
    }

    bool ok = true;
    GstBus* bus = gst_pipeline_get_bus(GST_PIPELINE(pipeline));
    gst_element_set_state(pipeline, GST_STATE_PAUSED);
    GstMessage* msg = gst_bus_timed_pop_filtered(
        bus, 3 * GST_SECOND,
        static_cast<GstMessageType>(GST_MESSAGE_ASYNC_DONE | GST_MESSAGE_ERROR));
    if (!msg || GST_MESSAGE_TYPE(msg) == GST_MESSAGE_ERROR)
        ok = false;
    if (msg) gst_message_unref(msg);

    gst_element_set_state(pipeline, GST_STATE_NULL);
    gst_object_unref(bus);
    gst_object_unref(pipeline);
    return ok;
}

static std::string detectEncoder()
{
    // Prefer NVIDIA hardware encoder (desktop GPU), but only if it actually works.
    const char* candidates[] = {
        "nvh264enc",          // gst-plugins-bad / nvcodec (desktop NVIDIA)
        "nvv4l2h264enc",      // Jetson V4L2 hardware encoder
    };
    for (auto name : candidates)
    {
        GstElementFactory* f = gst_element_factory_find(name);
        if (!f) continue;
        gst_object_unref(f);
        if (encoderWorks(name)) return name;
        log(std::string("CAM: ") + name + " element found but failed a functional test "
            "(unsupported on this GPU/driver) — skipping.");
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
// ZED grab loop — runs in a dedicated thread per camera
// ─────────────────────────────────────────────────────────────
static void grabLoop(CameraStream& cam)
{
    sl::RuntimeParameters rtp;
    rtp.enable_depth     = false;
    rtp.enable_fill_mode = false;

    sl::Mat left_image;

    log("CAM[" + std::to_string(cam.index) + "] Grab loop started");

    while (!g_exit && !cam.stop_requested)
    {
        sl::ERROR_CODE ec = cam.zed.grab(rtp);
        if (ec == sl::ERROR_CODE::SUCCESS)
        {
            cam.zed.retrieveImage(left_image, sl::VIEW::LEFT, sl::MEM::CPU);
            ++cam.frames_grabbed;

            // Push frame to GStreamer (if a client is connected)
            std::lock_guard<std::mutex> lk(cam.gst_mtx);
            if (cam.appsrc)
            {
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
        }
        else if (ec == sl::ERROR_CODE::END_OF_SVOFILE_REACHED)
        {
            break;
        }
        else
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    }

    log("CAM[" + std::to_string(cam.index) + "] Grab loop ended — grabbed:"
        + std::to_string(cam.frames_grabbed) + " pushed:" + std::to_string(cam.frames_pushed));
}

// ─────────────────────────────────────────────────────────────
// ZED connection lifecycle — connect on first RTSP client, disconnect on
// last. Idempotent and safe to call from shutdown as well as from the
// media-configure/unprepared signals: `connected` makes a second connect
// or disconnect on an already-(dis)connected camera a no-op.
// ─────────────────────────────────────────────────────────────
static bool connectCamera(CameraStream& cam)
{
    std::lock_guard<std::mutex> lk(cam.conn_mtx);
    if (cam.connected) return true;

    sl::InitParameters ip_params;
    ip_params.input.setFromStream(cam.sender_ip.c_str(), static_cast<unsigned short>(cam.sender_port));
    ip_params.depth_mode  = sl::DEPTH_MODE::NONE;  // no depth needed for re-streaming
    ip_params.sdk_verbose = false;

    log("CAM[" + std::to_string(cam.index) + "] Client requested this stream — connecting to "
        + cam.sender_ip + ":" + std::to_string(cam.sender_port) + " ...");

    sl::ERROR_CODE ec = cam.zed.open(ip_params);
    if (ec != sl::ERROR_CODE::SUCCESS)
    {
        log("CAM[" + std::to_string(cam.index) + "] FAILED to connect: "
            + std::string(sl::toString(ec).c_str()));
        return false;
    }

    auto info  = cam.zed.getCameraInformation();
    cam.width  = info.camera_configuration.resolution.width;
    cam.height = info.camera_configuration.resolution.height;

    cam.frames_grabbed  = 0;
    cam.frames_pushed   = 0;
    cam.stop_requested  = false;
    cam.grab_thread     = std::thread(grabLoop, std::ref(cam));
    cam.connected        = true;

    log("CAM[" + std::to_string(cam.index) + "] Connected — "
        + std::to_string(cam.width) + "x" + std::to_string(cam.height));
    return true;
}

// Stops receiving from the sender entirely — not just the encode/push side —
// so an unwatched camera costs zero network bandwidth, not just zero CPU.
static void disconnectCamera(CameraStream& cam)
{
    std::lock_guard<std::mutex> lk(cam.conn_mtx);
    if (!cam.connected) return;

    cam.stop_requested = true;
    if (cam.grab_thread.joinable())
        cam.grab_thread.join();
    cam.zed.close();
    cam.connected = false;

    log("CAM[" + std::to_string(cam.index) + "] No clients remaining — disconnected from sender");
}

// ─────────────────────────────────────────────────────────────
// GStreamer RTSP callbacks
// ─────────────────────────────────────────────────────────────

// Called when the shared media pipeline is destroyed (all clients disconnected)
static void onMediaUnprepared(GstRTSPMedia* /*media*/, CameraStream* cam)
{
    {
        std::lock_guard<std::mutex> lk(cam->gst_mtx);
        if (cam->appsrc)
        {
            gst_object_unref(cam->appsrc);
            cam->appsrc = nullptr;
        }
        cam->pts = 0;
    }
    // Drop the ZED connection itself, not just the GStreamer push target —
    // this is what makes an unwatched camera stop consuming network bandwidth
    // instead of just stopping mid-pipeline.
    disconnectCamera(*cam);
    log("CAM[" + std::to_string(cam->index) + "] RTSP pipeline unprepared (no clients)");
}

// Called when the shared media pipeline is created (first client connects)
static void onMediaConfigure(GstRTSPMediaFactory* /*factory*/,
                             GstRTSPMedia* media,
                             CameraStream* cam)
{
    if (!connectCamera(*cam))
    {
        // Leave appsrc unset: the client gets an empty/stalled stream rather
        // than a crash. connectCamera already logged why.
        log("CAM[" + std::to_string(cam->index) + "] Serving no data — sender unreachable");
        return;
    }

    GstElement* element = gst_rtsp_media_get_element(media);
    GstElement* appsrc  = gst_bin_get_by_name_recurse_up(GST_BIN(element), "src");

    if (!appsrc)
    {
        log("CAM[" + std::to_string(cam->index) + "] ERROR: could not find appsrc in pipeline");
        gst_object_unref(element);
        return;
    }

    // Configure appsrc
    GstCaps* caps = gst_caps_new_simple("video/x-raw",
        "format",    G_TYPE_STRING,   "BGRA",
        "width",     G_TYPE_INT,      cam->width,
        "height",    G_TYPE_INT,      cam->height,
        "framerate", GST_TYPE_FRACTION, g_fps, 1,
        nullptr);
    gst_app_src_set_caps(GST_APP_SRC(appsrc), caps);
    gst_caps_unref(caps);

    g_object_set(G_OBJECT(appsrc),
        "is-live",       TRUE,
        "format",        GST_FORMAT_TIME,
        "do-timestamp",  FALSE,
        nullptr);

    {
        std::lock_guard<std::mutex> lk(cam->gst_mtx);
        cam->appsrc = appsrc;   // grab loop will start pushing
        cam->pts    = 0;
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
           << " clients=" << (has_client ? "yes" : "no") << ") |";
    }
    log(ss.str());
    return TRUE;  // keep firing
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

    // ── Register camera mounts (no ZED connection yet) ───────
    // Connecting happens on demand in connectCamera(), the first time a client
    // requests a given mount — see onMediaConfigure below. Registering the
    // mount here only makes the URL requestable; it does not touch the sender.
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

        log("CAM[" + std::to_string(i) + "] Registered mount " + cam->mount_point
            + " -> " + ip + ":" + std::to_string(port) + " (connects on first client)");

        cameras.push_back(std::move(cam));
    }

    if (cameras.empty())
    {
        log("ERROR: No valid ZED sender endpoints given. Exiting.");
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
    log("Stream URLs (each connects to the sender only once requested):");
    for (const auto& cam : cameras)
        log("  rtsp://<this-host>:" + std::to_string(g_rtsp_port) + cam->mount_point);

    // ── GLib main loop ───────────────────────────────────────
    g_loop = g_main_loop_new(nullptr, FALSE);

    // Periodic status printer (every 10 s)
    g_timeout_add_seconds(10, onStatusTimeout, &cameras);

    log(std::to_string(cameras.size()) + " camera mount(s) registered, 0 connected. Press Ctrl+C to stop.");
    g_main_loop_run(g_loop);

    // ── Shutdown ─────────────────────────────────────────────
    log("Shutdown requested...");
    g_exit = true;

    // disconnectCamera is a no-op for any camera nobody ever watched.
    for (auto& cam : cameras)
        disconnectCamera(*cam);

    g_main_loop_unref(g_loop);
    g_source_remove(server_id);
    g_object_unref(server);

    log("All cameras stopped. Goodbye.");
    return 0;
}
