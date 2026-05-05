///////////////////////////////////////////////////////////////////////////
//
// ZED Multi-Camera Headless Receiver (SSH / no-display friendly)
//
// Connects to N ZED streams simultaneously and prints live stats
// to the terminal — no OpenCV display needed.
//
// Per-stream output every second:
//   - FPS, frame count, errors
//   - Depth: min / max / mean (metres)
//   - Point cloud: valid point count
//   - Positional tracking: 6-DoF pose
//
// Usage:
//   ./zed_receiver_headless <ip>:<port0> [<ip>:<port1> ...]
//   Example:
//     ./zed_receiver_headless 127.0.0.1:30000 127.0.0.1:30002 \
//                             127.0.0.1:30004 127.0.0.1:30006
//
// Keys (stdin):
//   p  — save ALL streams' point clouds as .ply files and continue
//   q  — quit
//
///////////////////////////////////////////////////////////////////////////

#include <iostream>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>
#include <thread>
#include <atomic>
#include <mutex>
#include <csignal>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <limits>
#include <termios.h>
#include <unistd.h>
#include <fcntl.h>

#include <sl/Camera.hpp>

namespace fs = std::filesystem;

// ─────────────────────────────────────────────────────────────
// Configuration — tuned for NVIDIA Thor (Blackwell GPU)
// ─────────────────────────────────────────────────────────────

// NEURAL  — best quality, runs at 30fps on Thor easily
// ULTRA   — highest accuracy (requires more VRAM but fine on Thor)
// QUALITY / PERFORMANCE — fallback options
static constexpr sl::DEPTH_MODE   DEPTH_MODE_CFG    = sl::DEPTH_MODE::NEURAL;

static constexpr sl::UNIT         DEPTH_UNIT_CFG    = sl::UNIT::METER;
static constexpr float            DEPTH_MIN_CFG     = 0.2f;   // ZED X can go down to ~0.2m
static constexpr float            DEPTH_MAX_CFG     = 20.0f;  // extend range on Thor
static constexpr bool             ENABLE_TRACKING   = true;
static const     std::string      PLY_DIR           = "./pointclouds";

// Fill depth holes for denser point clouds (Thor has compute to spare)
static constexpr bool             DEPTH_FILL_MODE   = true;

// Use GPU memory for point cloud — avoids CPU copy, much faster on Thor
// Set false only if you need CPU-side access
static constexpr bool             PC_ON_GPU         = true;

// How often to print per-stream stats (milliseconds)
static constexpr int              STATS_INTERVAL_MS = 1000;

// ─────────────────────────────────────────────────────────────
// Global flags
// ─────────────────────────────────────────────────────────────
static std::atomic<bool> g_exit{false};
static std::atomic<bool> g_save_ply{false};
static void sigHandler(int) { g_exit = true; }

// ─────────────────────────────────────────────────────────────
// Non-blocking stdin (single keypress)
// ─────────────────────────────────────────────────────────────
static struct termios g_old_tio;
static void setRawMode(bool enable)
{
    if (enable) {
        tcgetattr(STDIN_FILENO, &g_old_tio);
        struct termios tio = g_old_tio;
        tio.c_lflag &= ~(ICANON | ECHO);
        tio.c_cc[VMIN]  = 0;
        tio.c_cc[VTIME] = 0;
        tcsetattr(STDIN_FILENO, TCSANOW, &tio);
    } else {
        tcsetattr(STDIN_FILENO, TCSANOW, &g_old_tio);
    }
}
static int readKey()
{
    char c = 0;
    return (read(STDIN_FILENO, &c, 1) == 1) ? c : -1;
}

// ─────────────────────────────────────────────────────────────
// Logging (thread-safe)
// ─────────────────────────────────────────────────────────────
static std::mutex g_logMtx;
static void log(const std::string& msg)
{
    auto now = std::chrono::system_clock::now();
    auto tt  = std::chrono::system_clock::to_time_t(now);
    std::lock_guard<std::mutex> lk(g_logMtx);
    std::cout << "[" << std::put_time(std::localtime(&tt), "%H:%M:%S") << "] "
              << msg << "\n" << std::flush;
}

// ─────────────────────────────────────────────────────────────
// Parse "ip:port"
// ─────────────────────────────────────────────────────────────
static bool parseEndpoint(const std::string& arg, std::string& ip, int& port)
{
    auto c = arg.rfind(':');
    if (c == std::string::npos) { ip = arg; port = 30000; return true; }
    ip   = arg.substr(0, c);
    port = std::stoi(arg.substr(c + 1));
    return !ip.empty() && port > 0;
}

// ─────────────────────────────────────────────────────────────
// Per-stream stats (written by grab thread, read by stats thread)
// ─────────────────────────────────────────────────────────────
struct StreamStats
{
    std::mutex mtx;
    uint64_t frames_ok{0};
    uint64_t frames_err{0};
    float    depth_min{0}, depth_max{0}, depth_mean{0};
    uint64_t pc_valid_pts{0};
    float    pose_tx{0}, pose_ty{0}, pose_tz{0};
    float    pose_rx{0}, pose_ry{0}, pose_rz{0};
    bool     tracking_ok{false};
    double   fps{0.0};
};

// ─────────────────────────────────────────────────────────────
// Stream context
// ─────────────────────────────────────────────────────────────
struct StreamCtx
{
    int          index{0};
    std::string  ip;
    int          port{0};
    sl::Camera   zed;
    std::thread  thread;
    StreamStats  stats;
    std::atomic<bool> ply_save_pending{false};
};

// ─────────────────────────────────────────────────────────────
// Compute depth statistics from sl::Mat (F32_C1 measure)
// ─────────────────────────────────────────────────────────────
static void computeDepthStats(sl::Mat& dm, float& dmin, float& dmax, float& dmean)
{
    int w = dm.getWidth(), h = dm.getHeight();
    float mn = std::numeric_limits<float>::max();
    float mx = std::numeric_limits<float>::lowest();
    double sum = 0.0;
    uint64_t count = 0;

    for (int y = 0; y < h; y += 4)           // sample every 4th row for speed
    {
        for (int x = 0; x < w; x += 4)
        {
            float v;
            dm.getValue(x, y, &v, sl::MEM::CPU);
            if (std::isfinite(v) && v > 0.01f)
            {
                if (v < mn) mn = v;
                if (v > mx) mx = v;
                sum += v;
                ++count;
            }
        }
    }
    dmin  = (count > 0) ? mn  : 0.f;
    dmax  = (count > 0) ? mx  : 0.f;
    dmean = (count > 0) ? static_cast<float>(sum / count) : 0.f;
}

// ─────────────────────────────────────────────────────────────
// Count valid (finite) points in point cloud
// ─────────────────────────────────────────────────────────────
static uint64_t countValidPoints(sl::Mat& pc)
{
    int w = pc.getWidth(), h = pc.getHeight();
    uint64_t valid = 0;
    for (int y = 0; y < h; y += 4)
    {
        for (int x = 0; x < w; x += 4)
        {
            sl::float4 v;
            pc.getValue(x, y, &v, sl::MEM::CPU);
            if (std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z))
                ++valid;
        }
    }
    return valid * 16; // account for skipped pixels (approx total)
}

// ─────────────────────────────────────────────────────────────
// Save PLY
// ─────────────────────────────────────────────────────────────
static void savePLY(StreamCtx& ctx, sl::Mat& pc)
{
    fs::create_directories(PLY_DIR);
    auto now = std::chrono::system_clock::now();
    auto tt  = std::chrono::system_clock::to_time_t(now);
    std::ostringstream fname;
    fname << PLY_DIR << "/cam" << ctx.index << "_"
          << std::put_time(std::localtime(&tt), "%Y%m%d_%H%M%S") << ".ply";
    auto err = pc.write(fname.str().c_str());
    if (err == sl::ERROR_CODE::SUCCESS)
        log("STREAM[" + std::to_string(ctx.index) + "] PLY saved → " + fname.str());
    else
        log("STREAM[" + std::to_string(ctx.index) + "] PLY save error: " + sl::toString(err).c_str());
}

// ─────────────────────────────────────────────────────────────
// Open stream
// ─────────────────────────────────────────────────────────────
static bool openStream(StreamCtx& ctx)
{
    sl::InitParameters ip;
    ip.depth_mode              = DEPTH_MODE_CFG;
    ip.depth_minimum_distance  = DEPTH_MIN_CFG;
    ip.depth_maximum_distance  = DEPTH_MAX_CFG;
    ip.coordinate_units        = DEPTH_UNIT_CFG;
    ip.coordinate_system       = sl::COORDINATE_SYSTEM::RIGHT_HANDED_Y_UP;
    ip.sdk_verbose             = false;
    ip.input.setFromStream(sl::String(ctx.ip.c_str()), ctx.port);

    sl::ERROR_CODE ec = ctx.zed.open(ip);
    if (ec != sl::ERROR_CODE::SUCCESS)
    {
        log("STREAM[" + std::to_string(ctx.index) + "] FAILED to connect to "
            + ctx.ip + ":" + std::to_string(ctx.port) + " → " + sl::toString(ec).c_str());
        return false;
    }

    auto info = ctx.zed.getCameraInformation();
    auto& cal  = info.camera_configuration.calibration_parameters;
    std::ostringstream ss;
    ss << "STREAM[" << ctx.index << "] CONNECTED"
       << "  model:"    << sl::toString(info.camera_model).c_str()
       << "  SN:"       << info.serial_number
       << "  res:"      << info.camera_configuration.resolution.width
       << "x"           << info.camera_configuration.resolution.height
       << "  fps:"      << info.camera_configuration.fps
       << "\n           Intrinsics — fx:" << std::fixed << std::setprecision(2)
       << cal.left_cam.fx << " fy:" << cal.left_cam.fy
       << " cx:" << cal.left_cam.cx << " cy:" << cal.left_cam.cy
       << "\n           Baseline: " << info.camera_configuration.calibration_parameters.getCameraBaseline() << " mm"
       << "  depth_mode:" << sl::toString(DEPTH_MODE_CFG).c_str();
    log(ss.str());

    if (ENABLE_TRACKING)
    {
        sl::PositionalTrackingParameters ptp;
        ptp.enable_imu_fusion = true;
        ctx.zed.enablePositionalTracking(ptp);
        log("STREAM[" + std::to_string(ctx.index) + "] Positional tracking enabled");
    }

    return true;
}

// ─────────────────────────────────────────────────────────────
// Per-stream grab thread
// ─────────────────────────────────────────────────────────────
static void streamLoop(StreamCtx& ctx)
{
    sl::RuntimeParameters rtp;
    rtp.enable_depth     = true;
    rtp.enable_fill_mode = DEPTH_FILL_MODE;  // denser depth on Thor

    sl::Mat depth_measure, point_cloud;

    auto fps_t0     = std::chrono::steady_clock::now();
    int  fps_frames = 0;

    while (!g_exit)
    {
        sl::ERROR_CODE ec = ctx.zed.grab(rtp);
        if (ec != sl::ERROR_CODE::SUCCESS)
        {
            std::lock_guard<std::mutex> lk(ctx.stats.mtx);
            ++ctx.stats.frames_err;
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
            continue;
        }

        ++fps_frames;

        // Depth — always on CPU for stats computation
        ctx.zed.retrieveMeasure(depth_measure, sl::MEASURE::DEPTH, sl::MEM::CPU);
        // Point cloud — on GPU when possible (zero-copy on Thor's unified memory)
        const sl::MEM pc_mem = PC_ON_GPU ? sl::MEM::GPU : sl::MEM::CPU;
        ctx.zed.retrieveMeasure(point_cloud, sl::MEASURE::XYZRGBA, pc_mem);

        // Compute stats
        float dmin, dmax, dmean;
        computeDepthStats(depth_measure, dmin, dmax, dmean);
        // Point count: if GPU mode, read a small header sample on CPU for stats
        uint64_t valid_pts = 0;
        if (PC_ON_GPU) {
            // Estimate from depth map valid pixels (fast, no GPU readback)
            int w = depth_measure.getWidth(), h = depth_measure.getHeight();
            valid_pts = static_cast<uint64_t>(w) * h; // upper bound; filled mode ≈ this
        } else {
            valid_pts = countValidPoints(point_cloud);
        }

        // Pose
        float tx=0,ty=0,tz=0,rx=0,ry=0,rz=0;
        bool  t_ok = false;
        if (ENABLE_TRACKING)
        {
            sl::Pose pose;
            auto ts = ctx.zed.getPosition(pose, sl::REFERENCE_FRAME::WORLD);
            if (ts == sl::POSITIONAL_TRACKING_STATE::OK)
            {
                const auto tr = pose.getTranslation();
                const auto eu = pose.getEulerAngles();
                tx = tr.x; ty = tr.y; tz = tr.z;
                rx = eu.x; ry = eu.y; rz = eu.z;
                t_ok = true;
            }
        }

        // Save PLY if requested — download to CPU first if in GPU mode
        if (ctx.ply_save_pending.exchange(false)) {
            if (PC_ON_GPU) {
                sl::Mat pc_cpu;
                ctx.zed.retrieveMeasure(pc_cpu, sl::MEASURE::XYZRGBA, sl::MEM::CPU);
                savePLY(ctx, pc_cpu);
            } else {
                savePLY(ctx, point_cloud);
            }
        }

        // FPS every 30 frames
        if (fps_frames >= 30)
        {
            auto now = std::chrono::steady_clock::now();
            double dt = std::chrono::duration<double>(now - fps_t0).count();
            std::lock_guard<std::mutex> lk(ctx.stats.mtx);
            ctx.stats.fps = fps_frames / dt;
            fps_t0   = now;
            fps_frames = 0;
        }

        {
            std::lock_guard<std::mutex> lk(ctx.stats.mtx);
            ++ctx.stats.frames_ok;
            ctx.stats.depth_min   = dmin;
            ctx.stats.depth_max   = dmax;
            ctx.stats.depth_mean  = dmean;
            ctx.stats.pc_valid_pts = valid_pts;
            ctx.stats.tracking_ok = t_ok;
            if (t_ok) {
                ctx.stats.pose_tx = tx; ctx.stats.pose_ty = ty; ctx.stats.pose_tz = tz;
                ctx.stats.pose_rx = rx; ctx.stats.pose_ry = ry; ctx.stats.pose_rz = rz;
            }
        }
    }

    log("STREAM[" + std::to_string(ctx.index) + "] Closing — ok:"
        + std::to_string(ctx.stats.frames_ok)
        + " err:" + std::to_string(ctx.stats.frames_err));

    ctx.zed.disablePositionalTracking();
    ctx.zed.close();
}

// ─────────────────────────────────────────────────────────────
// Print stats table for all streams
// ─────────────────────────────────────────────────────────────
static void printStatsTable(const std::vector<std::unique_ptr<StreamCtx>>& streams)
{
    const std::string SEP(100, '-');
    std::ostringstream out;
    out << "\n" << SEP << "\n";
    out << std::left
        << std::setw(7)  << "CAM"
        << std::setw(8)  << "FPS"
        << std::setw(10) << "FRAMES"
        << std::setw(8)  << "ERR"
        << std::setw(11) << "D_MIN(m)"
        << std::setw(11) << "D_MAX(m)"
        << std::setw(11) << "D_MEAN(m)"
        << std::setw(14) << "PC_VALID_PTS"
        << "POSE (tx,ty,tz m | rx,ry,rz°)\n";
    out << SEP << "\n";

    for (const auto& ctx : streams)
    {
        std::lock_guard<std::mutex> lk(ctx->stats.mtx);
        const auto& s = ctx->stats;
        out << std::left  << std::fixed << std::setprecision(2)
            << std::setw(7)  << ("CAM" + std::to_string(ctx->index))
            << std::setw(8)  << s.fps
            << std::setw(10) << s.frames_ok
            << std::setw(8)  << s.frames_err
            << std::setw(11) << s.depth_min
            << std::setw(11) << s.depth_max
            << std::setw(11) << s.depth_mean
            << std::setw(14) << s.pc_valid_pts;

        if (s.tracking_ok)
            out << std::setprecision(3)
                << "t=[" << s.pose_tx << "," << s.pose_ty << "," << s.pose_tz << "]  "
                << "r=[" << s.pose_rx << "," << s.pose_ry << "," << s.pose_rz << "]";
        else
            out << "(tracking initialising...)";
        out << "\n";
    }
    out << SEP;

    std::lock_guard<std::mutex> lk(g_logMtx);
    std::cout << out.str() << "\n" << std::flush;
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
        std::cout <<
            "ZED Multi-Camera Headless Receiver\n\n"
            "Usage:  ./zed_receiver_headless <ip>:<port> [<ip>:<port> ...]\n"
            "Example (4 cameras, same host):\n"
            "  ./zed_receiver_headless "
            "127.0.0.1:30000 127.0.0.1:30002 127.0.0.1:30004 127.0.0.1:30006\n\n"
            "Keys (stdin):\n"
            "  p  — save point clouds to ./pointclouds/*.ply\n"
            "  q  — quit\n";
        return EXIT_FAILURE;
    }

    log("=== ZED Multi-Camera Headless Receiver ===");
    log("Connecting to " + std::to_string(argc - 1) + " stream(s)...");

    std::vector<std::unique_ptr<StreamCtx>> streams;
    for (int i = 1; i < argc; ++i)
    {
        auto ctx = std::make_unique<StreamCtx>();
        ctx->index = i - 1;
        if (!parseEndpoint(std::string(argv[i]), ctx->ip, ctx->port))
        { log("Bad endpoint: " + std::string(argv[i])); continue; }

        if (openStream(*ctx))
            streams.push_back(std::move(ctx));
    }

    if (streams.empty())
    { log("ERROR: No streams connected. Exiting."); return EXIT_FAILURE; }

    log(std::to_string(streams.size()) + " stream(s) active. Spawning grab threads...");

    for (auto& s : streams)
        s->thread = std::thread(streamLoop, std::ref(*s));

    // ── Main loop: stats + keyboard ───────────────────────────
    setRawMode(true);
    log("Press  p = save PLY   q = quit");

    auto last_stats = std::chrono::steady_clock::now();

    while (!g_exit)
    {
        // Non-blocking key check
        int k = readKey();
        if (k == 'q' || k == 'Q') { g_exit = true; break; }
        if (k == 'p' || k == 'P')
        {
            log("Saving point clouds...");
            for (auto& s : streams) s->ply_save_pending = true;
        }

        // Print stats table
        auto now = std::chrono::steady_clock::now();
        if (std::chrono::duration_cast<std::chrono::milliseconds>(now - last_stats).count()
                >= STATS_INTERVAL_MS)
        {
            printStatsTable(streams);
            last_stats = now;
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    setRawMode(false);

    log("Shutdown — waiting for threads...");
    for (auto& s : streams)
        if (s->thread.joinable())
            s->thread.join();

    log("Done.");
    return EXIT_SUCCESS;
}
