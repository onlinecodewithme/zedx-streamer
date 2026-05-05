///////////////////////////////////////////////////////////////////////////
//
// ZED Multi-Camera Network Receiver
//
// Connects to N ZED streams simultaneously.
// For each stream:
//   - Retrieves left + right stereo images
//   - Computes depth map (NEURAL quality)
//   - Generates a 3-D point cloud
//   - Optionally runs positional tracking
//
// Usage:
//   ./zed_receiver <ip>:<port0> [<ip>:<port1> ...]
//   Example: ./zed_receiver 192.168.1.100:30000 192.168.1.100:30002
//
// Controls (keyboard, OpenCV window):
//   Q / ESC  — quit
//   D        — toggle depth visualisation
//   P        — save point cloud snapshot (.ply)
//   S        — print per-stream stats
//
///////////////////////////////////////////////////////////////////////////

#include <iostream>
#include <string>
#include <sstream>
#include <vector>
#include <thread>
#include <atomic>
#include <csignal>
#include <mutex>
#include <chrono>
#include <iomanip>
#include <filesystem>
#include <cstring>

#include <sl/Camera.hpp>
#include <opencv2/opencv.hpp>

namespace fs = std::filesystem;

// ─────────────────────────────────────────────────────────────
// Configuration
// ─────────────────────────────────────────────────────────────
// Depth quality: ULTRA / QUALITY / PERFORMANCE / NEURAL
static constexpr sl::DEPTH_MODE   DEPTH_MODE      = sl::DEPTH_MODE::NEURAL;
static constexpr sl::UNIT         DEPTH_UNIT      = sl::UNIT::METER;
static constexpr float            DEPTH_MIN       = 0.3f;   // metres
static constexpr float            DEPTH_MAX       = 15.0f;  // metres
// Positional tracking — disable if you don't need it (saves compute)
static constexpr bool             ENABLE_TRACKING = true;
// Point cloud save directory
static const std::string          PLY_DIR         = "./pointclouds";

// ─────────────────────────────────────────────────────────────
// Global flags
// ─────────────────────────────────────────────────────────────
static std::atomic<bool> g_exit{false};
static std::atomic<bool> g_show_depth{true};
static std::atomic<bool> g_save_ply{false};

static void sigHandler(int) { g_exit = true; }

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
// Parse "IP:port" argument
// ─────────────────────────────────────────────────────────────
static bool parseEndpoint(const std::string& arg, std::string& ip, int& port)
{
    auto colon = arg.rfind(':');
    if (colon == std::string::npos) { ip = arg; port = 30000; return true; }
    ip   = arg.substr(0, colon);
    port = std::stoi(arg.substr(colon + 1));
    return !ip.empty() && port > 0;
}

// ─────────────────────────────────────────────────────────────
// sl::Mat → cv::Mat (zero-copy shared buffer)
// ─────────────────────────────────────────────────────────────
static cv::Mat slMat2cvMat(sl::Mat& input)
{
    int cv_type = -1;
    switch (input.getDataType())
    {
        case sl::MAT_TYPE::F32_C1: cv_type = CV_32FC1; break;
        case sl::MAT_TYPE::F32_C2: cv_type = CV_32FC2; break;
        case sl::MAT_TYPE::F32_C3: cv_type = CV_32FC3; break;
        case sl::MAT_TYPE::F32_C4: cv_type = CV_32FC4; break;
        case sl::MAT_TYPE::U8_C1:  cv_type = CV_8UC1;  break;
        case sl::MAT_TYPE::U8_C2:  cv_type = CV_8UC2;  break;
        case sl::MAT_TYPE::U8_C3:  cv_type = CV_8UC3;  break;
        case sl::MAT_TYPE::U8_C4:  cv_type = CV_8UC4;  break;
        default: cv_type = CV_8UC4; break;
    }
    return cv::Mat(input.getHeight(), input.getWidth(), cv_type,
                   input.getPtr<sl::uchar1>(sl::MEM::CPU));
}

// ─────────────────────────────────────────────────────────────
// Stream context
// ─────────────────────────────────────────────────────────────
struct StreamCtx
{
    int         index{0};
    std::string ip;
    int         port{0};
    sl::Camera  zed;
    std::thread thread;

    // Display frames (protected by mutex)
    std::mutex  frameMtx;
    cv::Mat     displayLeft;
    cv::Mat     displayDepth;
    cv::Mat     displayRight;

    // Stats
    uint64_t    frames_ok{0};
    uint64_t    frames_err{0};
    double      fps_actual{0.0};

    // Flag
    std::atomic<bool> ready{false};
};

// ─────────────────────────────────────────────────────────────
// Open one stream connection
// ─────────────────────────────────────────────────────────────
static bool openStream(StreamCtx& ctx)
{
    sl::InitParameters ip;
    ip.depth_mode              = DEPTH_MODE;
    ip.depth_minimum_distance  = DEPTH_MIN;
    ip.depth_maximum_distance  = DEPTH_MAX;
    ip.coordinate_units        = DEPTH_UNIT;
    ip.coordinate_system       = sl::COORDINATE_SYSTEM::RIGHT_HANDED_Y_UP;
    ip.sdk_verbose             = false;
    ip.input.setFromStream(sl::String(ctx.ip.c_str()), ctx.port);

    sl::ERROR_CODE ec = ctx.zed.open(ip);
    if (ec != sl::ERROR_CODE::SUCCESS)
    {
        log("STREAM[" + std::to_string(ctx.index) + "] Connect failed to "
            + ctx.ip + ":" + std::to_string(ctx.port) + " → " + sl::toString(ec).c_str());
        return false;
    }

    auto info = ctx.zed.getCameraInformation();
    log("STREAM[" + std::to_string(ctx.index) + "] Connected — model:"
        + sl::toString(info.camera_model).c_str()
        + "  SN:" + std::to_string(info.serial_number)
        + "  res:" + std::to_string(info.camera_configuration.resolution.width)
        + "x" + std::to_string(info.camera_configuration.resolution.height)
        + "  depth:" + sl::toString(DEPTH_MODE).c_str());

    // Calibration info (useful for point cloud fusion)
    auto& cal = info.camera_configuration.calibration_parameters;
    std::ostringstream ss;
    ss << "STREAM[" << ctx.index << "] Calibration — "
       << "fx:" << std::fixed << std::setprecision(2) << cal.left_cam.fx
       << " fy:" << cal.left_cam.fy
       << " cx:" << cal.left_cam.cx
       << " cy:" << cal.left_cam.cy
       << " baseline:" << info.camera_configuration.calibration_parameters.getCameraBaseline() << "mm";
    log(ss.str());

    // Positional tracking (optional)
    if (ENABLE_TRACKING)
    {
        sl::PositionalTrackingParameters ptp;
        ptp.enable_imu_fusion = true;
        ec = ctx.zed.enablePositionalTracking(ptp);
        if (ec != sl::ERROR_CODE::SUCCESS)
            log("STREAM[" + std::to_string(ctx.index) + "] Tracking init warning: " + sl::toString(ec).c_str());
        else
            log("STREAM[" + std::to_string(ctx.index) + "] Positional tracking enabled");
    }

    return true;
}

// ─────────────────────────────────────────────────────────────
// Save point cloud to PLY
// ─────────────────────────────────────────────────────────────
static void savePLY(StreamCtx& ctx)
{
    fs::create_directories(PLY_DIR);
    auto now = std::chrono::system_clock::now();
    auto tt  = std::chrono::system_clock::to_time_t(now);
    std::ostringstream fname;
    fname << PLY_DIR << "/cam" << ctx.index << "_"
          << std::put_time(std::localtime(&tt), "%Y%m%d_%H%M%S") << ".ply";

    sl::Mat pc;
    ctx.zed.retrieveMeasure(pc, sl::MEASURE::XYZRGBA, sl::MEM::CPU);
    auto err = pc.write(fname.str().c_str());
    if (err == sl::ERROR_CODE::SUCCESS)
        log("STREAM[" + std::to_string(ctx.index) + "] PLY saved → " + fname.str());
    else
        log("STREAM[" + std::to_string(ctx.index) + "] PLY save error: " + sl::toString(err).c_str());
}

// ─────────────────────────────────────────────────────────────
// Per-stream grab / process loop
// ─────────────────────────────────────────────────────────────
static void streamLoop(StreamCtx& ctx)
{
    sl::RuntimeParameters rtp;
    rtp.enable_depth     = true;
    rtp.enable_fill_mode = false;  // sparse depth — faster

    sl::Mat left_img, right_img, depth_img, point_cloud;

    auto fps_t0     = std::chrono::steady_clock::now();
    int  fps_frames = 0;

    ctx.ready = true;

    while (!g_exit)
    {
        sl::ERROR_CODE ec = ctx.zed.grab(rtp);
        if (ec != sl::ERROR_CODE::SUCCESS)
        {
            ++ctx.frames_err;
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
            continue;
        }

        ++ctx.frames_ok;
        ++fps_frames;

        // ── Retrieve images ────────────────────────────────────
        ctx.zed.retrieveImage(left_img,  sl::VIEW::LEFT,  sl::MEM::CPU);
        ctx.zed.retrieveImage(right_img, sl::VIEW::RIGHT, sl::MEM::CPU);

        // ── Retrieve depth ─────────────────────────────────────
        ctx.zed.retrieveImage(depth_img, sl::VIEW::DEPTH, sl::MEM::CPU);

        // ── Retrieve point cloud (CPU) ─────────────────────────
        ctx.zed.retrieveMeasure(point_cloud, sl::MEASURE::XYZRGBA, sl::MEM::CPU);

        // ── Save PLY on request ────────────────────────────────
        if (g_save_ply.exchange(false))
            savePLY(ctx);

        // ── Update display frames ──────────────────────────────
        {
            cv::Mat cvLeft  = slMat2cvMat(left_img);
            cv::Mat cvRight = slMat2cvMat(right_img);
            cv::Mat cvDepth = slMat2cvMat(depth_img);

            std::lock_guard<std::mutex> lk(ctx.frameMtx);
            // Convert BGRA→BGR for display
            cv::cvtColor(cvLeft,  ctx.displayLeft,  cv::COLOR_BGRA2BGR);
            cv::cvtColor(cvRight, ctx.displayRight, cv::COLOR_BGRA2BGR);
            cv::cvtColor(cvDepth, ctx.displayDepth, cv::COLOR_BGRA2BGR);
        }

        // ── FPS calc every 30 frames ───────────────────────────
        if (fps_frames >= 30)
        {
            auto now = std::chrono::steady_clock::now();
            double dt = std::chrono::duration<double>(now - fps_t0).count();
            ctx.fps_actual = fps_frames / dt;
            fps_t0   = now;
            fps_frames = 0;
        }

        // ── Positional tracking pose ───────────────────────────
        if (ENABLE_TRACKING && (ctx.frames_ok % 30 == 0))
        {
            sl::Pose pose;
            auto ts = ctx.zed.getPosition(pose, sl::REFERENCE_FRAME::WORLD);
            if (ts == sl::POSITIONAL_TRACKING_STATE::OK)
            {
                const auto t = pose.getTranslation();
                const auto r = pose.getEulerAngles();
                std::ostringstream ss;
                ss << "STREAM[" << ctx.index << "] Pose — "
                   << "t=[" << std::fixed << std::setprecision(3)
                   << t.x << "," << t.y << "," << t.z << "] "
                   << "euler=[" << r.x << "," << r.y << "," << r.z << "]";
                log(ss.str());
            }
        }
    }

    log("STREAM[" + std::to_string(ctx.index) + "] Closing — ok:"
        + std::to_string(ctx.frames_ok) + " err:" + std::to_string(ctx.frames_err)
        + " fps:" + std::to_string(static_cast<int>(ctx.fps_actual)));

    ctx.zed.disablePositionalTracking();
    ctx.zed.close();
}

// ─────────────────────────────────────────────────────────────
// Build an OpenCV tiled mosaic from all stream frames
// ─────────────────────────────────────────────────────────────
static cv::Mat buildMosaic(std::vector<std::unique_ptr<StreamCtx>>& streams,
                           int tile_w, int tile_h)
{
    const int n = static_cast<int>(streams.size());
    if (n == 0) return cv::Mat();

    // 2 columns: left | depth  (or left | right when depth off)
    const int cols = 2;
    const int rows = n;
    cv::Mat mosaic(rows * tile_h, cols * tile_w, CV_8UC3, cv::Scalar(20, 20, 20));

    for (int i = 0; i < n; ++i)
    {
        auto& ctx = *streams[i];
        cv::Mat left_tile, right_tile, depth_tile;

        {
            std::lock_guard<std::mutex> lk(ctx.frameMtx);
            if (!ctx.displayLeft.empty())  left_tile  = ctx.displayLeft.clone();
            if (!ctx.displayRight.empty()) right_tile = ctx.displayRight.clone();
            if (!ctx.displayDepth.empty()) depth_tile = ctx.displayDepth.clone();
        }

        // Left image
        if (!left_tile.empty())
        {
            cv::Mat resized;
            cv::resize(left_tile, resized, cv::Size(tile_w, tile_h));
            // Overlay label
            std::string label = "CAM" + std::to_string(ctx.index)
                              + " LEFT  " + std::to_string(static_cast<int>(ctx.fps_actual)) + "fps";
            cv::putText(resized, label, {8, 24}, cv::FONT_HERSHEY_SIMPLEX, 0.6, {0,255,0}, 2);
            resized.copyTo(mosaic(cv::Rect(0, i * tile_h, tile_w, tile_h)));
        }

        // Depth or right
        cv::Mat second = g_show_depth && !depth_tile.empty() ? depth_tile : right_tile;
        if (!second.empty())
        {
            cv::Mat resized;
            cv::resize(second, resized, cv::Size(tile_w, tile_h));
            std::string label2 = "CAM" + std::to_string(ctx.index)
                               + (g_show_depth ? " DEPTH" : " RIGHT");
            cv::putText(resized, label2, {8, 24}, cv::FONT_HERSHEY_SIMPLEX, 0.6, {0,200,255}, 2);
            resized.copyTo(mosaic(cv::Rect(tile_w, i * tile_h, tile_w, tile_h)));
        }
    }

    return mosaic;
}

// ─────────────────────────────────────────────────────────────
// main
// ─────────────────────────────────────────────────────────────
int main(int argc, char** argv)
{
    std::signal(SIGINT,  sigHandler);
    std::signal(SIGTERM, sigHandler);

    if (argc < 2)
    {
        std::cout << "ZED Multi-Camera Network Receiver\n\n"
                  << "Usage:  ./zed_receiver <ip>:<port> [<ip>:<port> ...]\n"
                  << "Example: ./zed_receiver 192.168.1.100:30000 192.168.1.100:30002\n\n"
                  << "Controls:\n"
                  << "  Q / ESC  — quit\n"
                  << "  D        — toggle depth / right view\n"
                  << "  P        — save point cloud (.ply)\n"
                  << "  S        — print stats\n";
        return EXIT_FAILURE;
    }

    log("=== ZED Multi-Camera Network Receiver ===");
    log("Connecting to " + std::to_string(argc - 1) + " stream(s)...");

    // ── Parse endpoints ───────────────────────────────────────
    std::vector<std::unique_ptr<StreamCtx>> streams;
    for (int i = 1; i < argc; ++i)
    {
        auto ctx = std::make_unique<StreamCtx>();
        ctx->index = i - 1;
        if (!parseEndpoint(std::string(argv[i]), ctx->ip, ctx->port))
        {
            log("Invalid endpoint: " + std::string(argv[i]));
            continue;
        }
        log("Stream[" + std::to_string(ctx->index) + "] → " + ctx->ip + ":" + std::to_string(ctx->port));
        if (openStream(*ctx))
            streams.push_back(std::move(ctx));
    }

    if (streams.empty())
    {
        log("ERROR: Could not connect to any stream.");
        return EXIT_FAILURE;
    }

    // ── Spawn per-stream threads ──────────────────────────────
    for (auto& s : streams)
        s->thread = std::thread(streamLoop, std::ref(*s));

    // Wait briefly for threads to start
    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    // ── Display loop (main thread) ────────────────────────────
    const int TILE_W = 640;
    const int TILE_H = 360;
    const std::string WIN = "ZED Receiver";
    cv::namedWindow(WIN, cv::WINDOW_NORMAL);
    cv::resizeWindow(WIN, TILE_W * 2, TILE_H * static_cast<int>(streams.size()));

    while (!g_exit)
    {
        cv::Mat mosaic = buildMosaic(streams, TILE_W, TILE_H);
        if (!mosaic.empty())
            cv::imshow(WIN, mosaic);

        int key = cv::waitKey(16);  // ~60 Hz UI refresh
        switch (key & 0xFF)
        {
            case 'q': case 27 /* ESC */: g_exit = true; break;
            case 'd': g_show_depth = !g_show_depth;
                      log("Depth view: " + std::string(g_show_depth ? "ON" : "OFF")); break;
            case 'p': g_save_ply = true;
                      log("Point cloud save requested..."); break;
            case 's':
                for (const auto& s : streams)
                    log("STREAM[" + std::to_string(s->index) + "] frames_ok:"
                        + std::to_string(s->frames_ok)
                        + " fps:" + std::to_string(static_cast<int>(s->fps_actual)));
                break;
        }
    }

    // ── Shutdown ──────────────────────────────────────────────
    log("Shutdown — waiting for stream threads...");
    cv::destroyAllWindows();
    for (auto& s : streams)
        if (s->thread.joinable())
            s->thread.join();

    log("Receiver exited cleanly.");
    return EXIT_SUCCESS;
}
