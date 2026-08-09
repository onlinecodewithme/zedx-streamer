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

#include <sl/Camera.hpp>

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
// Global shutdown flag
// ─────────────────────────────────────────────────────────────
static std::atomic<bool> g_exit{false};

static void sigHandler(int) { g_exit = true; }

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
    uint64_t         frames_grabbed{0};
    uint64_t         frames_dropped{0};
};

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
// Per-camera grab loop (runs in its own thread)
// ─────────────────────────────────────────────────────────────
static void grabLoop(CameraCtx& ctx)
{
    ctx.running = true;
    sl::RuntimeParameters rtp;
    rtp.enable_depth     = false;
    rtp.enable_fill_mode = false;

    while (!g_exit)
    {
        sl::ERROR_CODE ec = ctx.zed.grab(rtp);
        if (ec == sl::ERROR_CODE::SUCCESS)
        {
            ++ctx.frames_grabbed;
        }
        else if (ec == sl::ERROR_CODE::END_OF_SVOFILE_REACHED)
        {
            break;
        }
        else
        {
            ++ctx.frames_dropped;
            // Brief back-off on transient errors
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    }

    log("CAM[" + std::to_string(ctx.index) + "] Stopping — grabbed:"
        + std::to_string(ctx.frames_grabbed)
        + " dropped:" + std::to_string(ctx.frames_dropped));

    ctx.zed.disableStreaming();
    ctx.zed.close();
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
           << " frames=" << c->frames_grabbed << ") |";
    }
    log(ss.str());
}

// ─────────────────────────────────────────────────────────────
// main
// ─────────────────────────────────────────────────────────────
int main(int argc, char** argv)
{
    std::signal(SIGINT,  sigHandler);
    std::signal(SIGTERM, sigHandler);

    log("=== ZED Multi-Camera Network Streamer (Sender) ===");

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
            log("Skipping SN:" + std::to_string(dev_list[i].serial_number) + " (not available)");
            continue;
        }

        auto ctx = std::make_unique<CameraCtx>();
        ctx->index         = i;
        ctx->serial_number = dev_list[i].serial_number;
        ctx->port          = base_port + 2 * i;   // each stream needs 2 consecutive ports

        if (openAndStream(*ctx))
        {
            cameras.push_back(std::move(ctx));
            // Give Jetson NvVIC/CMA allocator time to settle before hitting it again
            std::this_thread::sleep_for(std::chrono::seconds(3));
        }
    }

    if (cameras.empty())
    {
        log("ERROR: Failed to open any camera. Exiting.");
        return EXIT_FAILURE;
    }

    log(std::to_string(cameras.size()) + " camera(s) streaming. Press Ctrl+C to stop.");
    log("Receiver command examples:");
    for (const auto& c : cameras)
    {
        log("  Camera " + std::to_string(c->index) + ": ./zed_receiver <this-host-ip>:" + std::to_string(c->port));
    }

    // ── Spawn grab threads ────────────────────────────────────
    for (auto& c : cameras)
        c->thread = std::thread(grabLoop, std::ref(*c));

    // ── Main loop: print status every 5 s ────────────────────
    auto last_status = std::chrono::steady_clock::now();
    while (!g_exit)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        auto now = std::chrono::steady_clock::now();
        if (std::chrono::duration_cast<std::chrono::seconds>(now - last_status).count() >= 5)
        {
            printStatus(cameras);
            last_status = now;
        }
    }

    // ── Shutdown ──────────────────────────────────────────────
    log("Shutdown requested — waiting for threads...");
    for (auto& c : cameras)
        if (c->thread.joinable())
            c->thread.join();

    log("All cameras stopped. Goodbye.");
    return EXIT_SUCCESS;
}
