# ZED Multi-Camera Network Streamer — Documentation

## Table of Contents
1. [Architecture Overview](#1-architecture-overview)
2. [Hardware & Software Requirements](#2-hardware--software-requirements)
3. [Project Structure](#3-project-structure)
4. [Building from Source](#4-building-from-source)
5. [Sender](#5-sender)
6. [Receiver — Headless (SSH)](#6-receiver--headless-ssh)
7. [Receiver — Display (OpenCV)](#7-receiver--display-opencv)
8. [RTSP Bridge](#8-rtsp-bridge)
9. [System Service (Auto-start)](#9-system-service-auto-start)
10. [Network Setup & Firewall](#10-network-setup--firewall)
11. [Deploying on NVIDIA Thor](#11-deploying-on-nvidia-thor)
12. [Performance Tuning](#12-performance-tuning)
13. [Troubleshooting](#13-troubleshooting)
14. [Configuration Reference](#14-configuration-reference)
15. [Data Output Reference](#15-data-output-reference)

---

## 1. Architecture Overview

```
SENDER (Jetson Orin)                        GbE / 10GbE LAN
  ZED X cam 0 ──┐
  ZED X cam 1 ──┤  H.265 encode (NVENC)   ──────▶  port 30000 / 30002 / 30004 / 30006
  ZED X cam 2 ──┤  one thread / camera
  ZED X cam 3 ──┘

RECEIVER (NVIDIA Thor / workstation)
  Stream 0 → H.265 decode → NEURAL depth → Point cloud → Pose
  Stream 1 → H.265 decode → NEURAL depth → Point cloud → Pose
  Stream 2 → H.265 decode → NEURAL depth → Point cloud → Pose
  Stream 3 → H.265 decode → NEURAL depth → Point cloud → Pose
```

**Key design decisions:**
- **Pure IP stream** — no ROS, no DDS. Raw UDP via ZED SDK's built-in H.265/RTP streaming layer.
- **No depth on sender** — `DEPTH_MODE::NONE` on the Jetson frees the GPU entirely for NVENC encoding.
- **One thread per camera** — fully parallel, no shared locks between camera grab loops.
- **Each stream uses 2 consecutive UDP ports** (RTP + RTCP), so 4 cameras = ports 30000–30007.

---

## 2. Hardware & Software Requirements

### Sender (Jetson host)

| Item | Requirement |
|------|-------------|
| Board | Jetson Orin NX / AGX Orin or equivalent |
| Cameras | Up to 4× ZED X (stereo) via USB3 or GMSL |
| ZED SDK | ≥ 4.x |
| CUDA | 12.x (must match ZED SDK) |
| Compiler | GCC 9+ with C++17 |
| CMake | ≥ 3.10 |
| Network | Gigabit Ethernet (32 Mbps sustained for 4 cams @ 8 Mbps each) |

### Receiver (Thor / workstation)

| Item | Requirement |
|------|-------------|
| GPU | NVIDIA GPU with CUDA 12.x (Thor Blackwell recommended) |
| ZED SDK | ≥ 4.x — **no physical ZED camera required** |
| OpenCV | ≥ 4.x (only for the display receiver) |
| Compiler | GCC 9+ with C++17 |
| CMake | ≥ 3.10 |
| Network | Gigabit Ethernet |

> **Note:** ZED SDK must be installed on the receiver machine even without cameras. It handles H.265 decoding, depth inference (TensorRT), and point cloud generation entirely in GPU.

---

## 3. Project Structure

```
zed-streamer/
├── build.sh                        ← One-shot build script (sender + receiver)
├── zed-sender.service              ← systemd auto-start service (sender)
├── DOCS.md                         ← This documentation
├── README.md                       ← Quick-start reference
│
├── sender/
│   ├── CMakeLists.txt
│   └── src/main.cpp                ← Sender: opens all cameras, streams H.265
│
├── receiver/
│   ├── CMakeLists.txt
│   └── src/
│       ├── main.cpp                ← Display receiver (OpenCV mosaic window)
│       └── main_headless.cpp       ← Headless receiver (SSH / terminal stats table)
│
└── rtsp-bridge/
    ├── CMakeLists.txt
    ├── README.md                   ← Dedicated RTSP bridge documentation
    ├── zed-rtsp-bridge.service     ← systemd auto-start service (RTSP bridge)
    └── src/main.cpp                ← Receives ZED streams → re-publishes as RTSP/H.264
```

**Built binaries:**
```
sender/build/zed_sender
receiver/build/zed_receiver
receiver/build/zed_receiver_headless
rtsp-bridge/build/zed_rtsp_bridge
```

---

## 4. Building from Source

### Quick build (both components)

```bash
cd ~/Documents/zed-streamer
chmod +x build.sh
./build.sh
```

### Manual build

```bash
# Sender only
cd ~/Documents/zed-streamer/sender
mkdir -p build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release
make -j$(nproc)

# Receiver only
cd ~/Documents/zed-streamer/receiver
mkdir -p build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release
make -j$(nproc)
```

---

## 5. Sender

### Running

```bash
# Default: all detected cameras, port 30000, 30fps, 8000 kbps/cam
./sender/build/zed_sender

# Custom: [base_port] [fps] [bitrate_kbps]
./sender/build/zed_sender 30000 30 8000
```

### Port assignment

| Camera | Port (RTP) | Port+1 (RTCP) |
|--------|-----------|--------------|
| 0 | 30000 | 30001 |
| 1 | 30002 | 30003 |
| 2 | 30004 | 30005 |
| 3 | 30006 | 30007 |

### How it works

1. Calls `sl::Camera::getDeviceList()` to auto-detect all connected ZED cameras.
2. For each available camera: opens with `DEPTH_MODE::NONE` (no depth — saves Jetson GPU), then calls `enableStreaming()` with H.265 on the assigned port.
3. Spawns one `grabLoop()` thread per camera. Each thread calls `zed.grab()` in a tight loop; the SDK encodes and sends each frame over UDP automatically.
4. Main thread prints a status line every 5 seconds with per-camera frame counts.
5. On `Ctrl+C` / `SIGTERM`: sets `g_exit`, threads drain, `disableStreaming()` and `close()` are called cleanly.

### Configuration (`sender/src/main.cpp`)

| Constant | Default | Effect |
|----------|---------|--------|
| `BASE_PORT` | 30000 | First camera's RTP port |
| `CAMERA_FPS` | 30 | Capture FPS (15/30/60/120) |
| `STREAM_BITRATE` | 8000 kbps | Per-camera H.265 bitrate |
| `STREAM_CHUNK` | 16384 bytes | UDP packet chunk size |
| `CODEC` | H265 | `H264` also supported |
| `RESOLUTION` | AUTO | HD1200 on ZED X; can force HD720/SVGA |

### Bandwidth estimates

| Resolution | FPS | Bitrate/cam | 4 cams total |
|------------|-----|-------------|--------------|
| HD1200 (1920×1200) | 30 | 8 Mbps | **32 Mbps** |
| HD720 (1280×720) | 60 | 6 Mbps | **24 Mbps** |
| SVGA (752×480) | 120 | 4 Mbps | **16 Mbps** |

---

## 6. Receiver — Headless (SSH)

Best for SSH sessions, servers, and automated pipelines.

### Running

```bash
./receiver/build/zed_receiver_headless \
  192.168.1.100:30000 \
  192.168.1.100:30002 \
  192.168.1.100:30004 \
  192.168.1.100:30006
```

### Keyboard controls (stdin)

| Key | Action |
|-----|--------|
| `p` | Save all point clouds to `./pointclouds/*.ply` |
| `q` | Quit cleanly |

### Stats table output (every 1 second)

```
CAM    FPS    FRAMES   ERR   D_MIN(m)  D_MAX(m)  D_MEAN(m)  PC_VALID_PTS  POSE
CAM0   30.0   900      0     0.31      14.97      2.41       1960000       t=[x,y,z]  r=[rx,ry,rz]
```

| Column | Description |
|--------|-------------|
| `FPS` | Actual processed frames per second |
| `FRAMES` | Total frames received since start |
| `ERR` | Failed `grab()` calls (target: 0) |
| `D_MIN/MAX/MEAN` | Depth statistics for current frame (metres) |
| `PC_VALID_PTS` | Estimated valid 3D points in current frame |
| `POSE` | Translation (m) + Euler angles (°) from IMU fusion |

### Configuration (`receiver/src/main_headless.cpp`)

| Constant | Default | Effect |
|----------|---------|--------|
| `DEPTH_MODE_CFG` | NEURAL | ULTRA/QUALITY/PERFORMANCE also valid |
| `DEPTH_FILL_MODE` | true | Fill depth holes for denser point cloud |
| `PC_ON_GPU` | true | Keep point cloud in GPU VRAM |
| `DEPTH_MIN_CFG` | 0.2 m | Minimum depth range |
| `DEPTH_MAX_CFG` | 20.0 m | Maximum depth range |
| `ENABLE_TRACKING` | true | 6-DoF IMU-fused positional tracking |
| `STATS_INTERVAL_MS` | 1000 | Stats print interval (ms) |

---

## 7. Receiver — Display (OpenCV)

For workstations with a monitor or X11 forwarding.

### Running

```bash
DISPLAY=:0 ./receiver/build/zed_receiver \
  192.168.1.100:30000 \
  192.168.1.100:30002 \
  192.168.1.100:30004 \
  192.168.1.100:30006
```

### Window layout

Each camera occupies one row: left image | depth (or right image).

### Keyboard controls

| Key | Action |
|-----|--------|
| `Q` / `ESC` | Quit |
| `D` | Toggle depth ↔ right image in second column |
| `P` | Save point cloud snapshot (`.ply`) |
| `S` | Print per-stream FPS stats to console |

---

## 8. RTSP Bridge

The RTSP bridge is a lightweight C++ service that runs on the **workstation** and re-publishes ZED SDK streams as standard **RTSP/H.264** — viewable by any RTSP client (VLC, FFmpeg, GStreamer, OBS, Python/OpenCV) without the ZED SDK.

```bash
# Build on workstation (requires ZED SDK + GStreamer)
cd rtsp-bridge && mkdir -p build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release && make -j$(nproc)

# Run
./zed_rtsp_bridge 192.168.1.110:30000 192.168.1.110:30002 192.168.1.110:30004 192.168.1.110:30006

# View with VLC
vlc rtsp://workstation-ip:8554/cam0
```

👉 See [`rtsp-bridge/README.md`](rtsp-bridge/README.md) for full setup, prerequisites, and usage guide.

---

## 9. System Service (Auto-start)

### Install

```bash
sudo cp ~/Documents/zed-streamer/zed-sender.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now zed-sender.service
```

### Manage

```bash
sudo systemctl status zed-sender       # Check status
journalctl -u zed-sender -f            # Follow live logs
sudo systemctl restart zed-sender      # Restart
sudo systemctl stop zed-sender         # Stop
sudo systemctl disable zed-sender      # Disable auto-start
```

### Key service settings

| Setting | Value | Reason |
|---------|-------|--------|
| `ExecStartPre=/bin/sleep 5` | 5 s | USB3 device enumeration time |
| `Restart=on-failure` | — | Auto-recover from crashes |
| `RestartSec=10` | 10 s | Cooldown before restart attempt |
| `User=user` | non-root | ZED SDK requires non-root permissions |
| `After=systemd-udev-settle.service` | — | Waits for all USB devices to settle |

### After rebuilding the binary

```bash
# No need to reinstall the service — just restart it
sudo systemctl restart zed-sender
```

---

## 9. Network Setup & Firewall

### Open UDP ports on sender (Jetson)

```bash
sudo ufw allow 30000:30007/udp
```

### Verify ports are open (after sender starts)

```bash
ss -ulnp | grep -E '3000[0-7]'
```

### Verify stream is reachable from receiver

```bash
nc -u -z 192.168.1.100 30000 && echo "Port reachable"
```

### Bandwidth test

```bash
# On sender
iperf3 -s

# On receiver — test 40 Mbps UDP (headroom over 32 Mbps)
iperf3 -c 192.168.1.100 -u -b 40M -t 10
```

### Optional: jumbo frames (reduces CPU overhead)

```bash
# Set on both machines
sudo ip link set eth0 mtu 9000
```

---

## 10. Deploying on NVIDIA Thor

### Setup

```bash
# 1. Install ZED SDK on Thor (no cameras needed)
chmod +x ZED_SDK_*.run && ./ZED_SDK_*.run -- silent skip_tools

# 2. Copy receiver source
scp -r user@jetson-ip:~/Documents/zed-streamer/receiver/ ~/zed-receiver/

# 3. Build on Thor
cd ~/zed-receiver && mkdir build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release && make -j$(nproc)

# 4. Run
./zed_receiver_headless \
  192.168.1.100:30000 192.168.1.100:30002 \
  192.168.1.100:30004 192.168.1.100:30006
```

### TensorRT engine caching

On first run, ZED SDK compiles TensorRT engines for NEURAL depth. This takes **3–10 minutes** on first launch. Subsequent starts use cached engines and begin immediately.

```bash
ls ~/.config/zed/models/    # Verify cache exists after first run
```

### Expected performance on Thor

| Metric | Value |
|--------|-------|
| Depth mode | NEURAL (full quality) |
| Streams | 4 simultaneous |
| FPS per stream | ~30 fps (full rate) |
| Point cloud | ~2M valid points per camera per frame |
| GPU utilisation | Low–medium (significant headroom for user processing) |

---

## 11. Performance Tuning

### Sender (Jetson)

```cpp
// Lower FPS → lower bandwidth
static constexpr int CAMERA_FPS = 15;

// Lower resolution → more FPS headroom
static constexpr sl::RESOLUTION RESOLUTION = sl::RESOLUTION::HD720;

// Lower bitrate → more compression, less network load
static constexpr int STREAM_BITRATE = 4000;  // kbps
```

```bash
# Max Jetson performance mode
sudo nvpmodel -m 0 && sudo jetson_clocks
```

### Receiver (Thor)

```cpp
// Maximum depth accuracy
static constexpr sl::DEPTH_MODE DEPTH_MODE_CFG = sl::DEPTH_MODE::ULTRA;

// Disable tracking if not needed
static constexpr bool ENABLE_TRACKING = false;

// Disable fill for faster (sparser) depth
static constexpr bool DEPTH_FILL_MODE = false;
```

---

## 12. Troubleshooting

### Cameras show "not available"

Another process has the camera open.

```bash
pkill -f zed_sender && pkill -f ZED && sleep 3
./sender/build/zed_sender
```

### One camera drops and never comes back / only 3 of 4 start / `failed to pin memory for NvVIC`

Symptom: one camera stops after a while (its `frames=` stops climbing) and only
a restart brings it back; or the 3rd camera won't open with
`CAMERA STREAM FAILED TO START`. Kernel log shows
`Module_id 56 ... failed to pin memory for NvVIC`.

**Primary cause: a stuck camera leaks pinned/CMA memory.** The old grab loop
spun on `grab()` errors forever; the ZED SDK's NvVIC path leaked pinned buffers
each iteration (`failed to unpin memory, no such handle being tracked`). Over
~10 min the CMA pool drains to near zero, after which no camera can recover and
the next `enableStreaming()` fails. Check while the sender runs:

```bash
grep Cma /proc/meminfo      # CmaFree collapsing toward 0 = the leak
```

**Recovery:** reboot to clear the leaked CMA. The current sender/bridge no
longer spin — they give the SDK 10 s to self-recover a bad camera, then do a
full close/reopen with backoff (watch for `LOST` / `Reconnected` and
`reconnects=` in the STATUS line), and retry each camera 5× at startup. With
that, 4 cameras run with ~184 MB CMA free to spare.

**If NvVIC errors persist (chronic VIC pressure — one camera runs slightly
slow):**

```bash
sudo jetson_clocks          # lock EMC/VIC/GPU to max (governor -> performance)
                            # not persistent across reboot; wrap in a boot unit
```

Optional extra headroom: add `cma=512M` to the `APPEND` line of the default
entry in `/boot/extlinux/extlinux.conf` and reboot. Or lower `CAMERA_FPS` to 15
in [sender/src/main.cpp](sender/src/main.cpp) — keep `RESOLUTION::AUTO`, since
forcing a lower resolution adds a VIC rescale and makes it worse.

### Automatic recovery (what restarts what)

| Failure | Who handles it | Downtime |
|---|---|---|
| One camera returns errors (GMSL glitch, unplug) | grab thread closes + reopens just that camera; others keep streaming | ~10 s + backoff |
| Camera not available at startup | started without it, retried in the background until it appears | until it appears |
| Camera thread stuck inside the SDK (no errors, no frames) | process exits after 45 s (`FATAL: ... thread stuck`), systemd restarts it | ~1 min |
| Main loop deadlocked | systemd watchdog (`WatchdogSec=60`) kills it, then restarts | ~1 min |
| Crash / any exit | `Restart=always`, no restart limit | ~5 s + camera open |
| Sender restarted | rtsp-bridge sees the stream drop and reconnects on its own; RTSP clients stay connected | ~10–20 s |

After changing a `.service` file, re-install it:

```bash
sudo cp zed-sender.service /etc/systemd/system/
sudo systemctl daemon-reload && sudo systemctl restart zed-sender
```

### Remote control API (restart cameras from other applications)

The sender serves an HTTP + WebSocket API on port **8091** (`ZED_API_PORT`,
`0` disables it). If `ZED_API_TOKEN` is set, every call except `/api/health`
needs `Authorization: Bearer <token>` or `?token=<token>` in the URL.

A camera **restart** is a close + reopen of that camera inside the running
sender; the other cameras keep streaming. "All" restarts them one at a time,
3 s apart, so they don't hit NvVIC/CMA together. A **service restart** exits
the whole process and systemd starts it again (all streams drop briefly).

**HTTP**

| Method | Path | Result |
|---|---|---|
| GET  | `/api/health` | `{"ok":true}` (no token needed) |
| GET  | `/api/status` | uptime, `cma_free_kb`, per camera: `state`, `fps`, `frames`, `dropped`, `reconnects`, `manual_restarts` |
| POST | `/api/cameras/restart` | restart all cameras → `202` |
| POST | `/api/cameras/{n}/restart` | restart camera *n* → `202`, or `404` |
| POST | `/api/service/restart` | exit; systemd restarts the sender → `202` |

```bash
curl -X POST -H "Authorization: Bearer $TOKEN" http://<jetson-ip>:8091/api/cameras/restart
curl -H "Authorization: Bearer $TOKEN" http://<jetson-ip>:8091/api/status
```

`202` means the restart has started; watch `state` (`restart_pending` →
`reconnecting` → `streaming`) in the status or the WebSocket events.

**WebSocket** — `ws://<jetson-ip>:8091/ws?token=<token>`

Every message from the server is `{"topic": ..., "time": <unix ms>, "data": {...}}`:

| topic | when | data |
|---|---|---|
| `status` | on connect, then every 5 s | same as `GET /api/status` |
| `event` | as it happens | `{"camera":n,"serial":...,"event":...,"detail":...}` with event = `restart_requested`, `reconnecting`, `reconnected`, `reconnect_failed`, `grab_error`, `recovered`, `process_stuck` |
| `reply` | answer to a command | `{"ok":true/false, "op":..., "id":<echoed>, ...}` |

Commands from the client:

```json
{"op": "restart", "camera": "all", "id": 1}
{"op": "restart", "camera": 2}
{"op": "status"}
{"op": "restart_service"}
{"op": "ping"}
```

```python
import websocket, json   # pip install websocket-client
ws = websocket.create_connection("ws://<jetson-ip>:8091/ws?token=TOKEN")
ws.send(json.dumps({"op": "restart", "camera": "all"}))
while True:
    print(json.loads(ws.recv()))
```

### Receiver fails to connect

1. Confirm sender is running: `sudo systemctl status zed-sender`
2. Test port reachability: `nc -u -z <sender-ip> 30000`
3. Check firewall: `sudo ufw status`

### Low FPS on receiver

- On the Jetson (self-test): expected — GPU is shared with sender. Use Thor for production.
- On Thor: first run compiles TensorRT (~5 min). Check `nvidia-smi` GPU utilisation.
- Try `DEPTH_MODE::PERFORMANCE` to rule out network as bottleneck.

### Depth values are NaN

- Scene may be too close (`< DEPTH_MIN`) or too far (`> DEPTH_MAX`).
- Verify `DEPTH_MODE_CFG` is not `NONE` on receiver.
- Ensure scene has enough texture (NEURAL depth needs visual features).

### Service won't start — cameras not found

Increase startup delay:

```bash
sudo systemctl edit zed-sender
```
```ini
[Service]
ExecStartPre=/bin/sleep 10
```

### PLY files are empty or not created

Default save path is `./pointclouds/` relative to `WorkingDirectory` in the service (`/home/user/Documents/zed-streamer/pointclouds/`). Check:

```bash
ls ~/Documents/zed-streamer/pointclouds/
```

---

## 13. Configuration Reference

### Sender — `sender/src/main.cpp`

```cpp
static constexpr int    BASE_PORT      = 30000;
static constexpr int    CAMERA_FPS     = 30;
static constexpr int    STREAM_BITRATE = 8000;     // kbps per camera
static constexpr int    STREAM_CHUNK   = 16384;    // bytes
static constexpr sl::STREAMING_CODEC CODEC      = sl::STREAMING_CODEC::H265;
static constexpr sl::RESOLUTION      RESOLUTION = sl::RESOLUTION::AUTO;
```

### Receiver headless — `receiver/src/main_headless.cpp`

```cpp
static constexpr sl::DEPTH_MODE DEPTH_MODE_CFG   = sl::DEPTH_MODE::NEURAL;
static constexpr sl::UNIT       DEPTH_UNIT_CFG   = sl::UNIT::METER;
static constexpr float          DEPTH_MIN_CFG    = 0.2f;
static constexpr float          DEPTH_MAX_CFG    = 20.0f;
static constexpr bool           ENABLE_TRACKING  = true;
static constexpr bool           DEPTH_FILL_MODE  = true;
static constexpr bool           PC_ON_GPU        = true;
static constexpr int            STATS_INTERVAL_MS = 1000;
```

---

## 14. Data Output Reference

### Per-stream data available on receiver

| Data | ZED SDK call | Memory | Format |
|------|-------------|--------|--------|
| Left image | `retrieveImage(VIEW::LEFT)` | CPU | BGRA U8 |
| Right image | `retrieveImage(VIEW::RIGHT)` | CPU | BGRA U8 |
| Depth colourised | `retrieveImage(VIEW::DEPTH)` | CPU | BGRA U8 |
| Depth raw float | `retrieveMeasure(MEASURE::DEPTH)` | CPU | F32 metres/pixel |
| Point cloud | `retrieveMeasure(MEASURE::XYZRGBA)` | GPU | F32×4 per pixel |
| 6-DoF pose | `getPosition(pose, REFERENCE_FRAME::WORLD)` | — | Translation + quaternion |
| IMU data | `getSensorsData(sd, TIME_REFERENCE::IMAGE)` | — | Accel, gyro, temp |

### Point cloud format (XYZRGBA)

Each pixel → `sl::float4`:
- `x, y, z` — 3D position in metres (right-handed Y-up world frame)
- `w` — packed RGBA colour (cast to `uint32_t` for colour extraction)
- `NaN` = invalid / occluded pixel

### Pose coordinate system

- **Frame:** `COORDINATE_SYSTEM::RIGHT_HANDED_Y_UP`
- **Reference:** `REFERENCE_FRAME::WORLD` (identity at launch)
- **Units:** metres (translation), degrees (Euler angles)
- **Access:** `pose.getTranslation()`, `pose.getOrientation()`, `pose.getEulerAngles()`

### Calibration (printed at stream connect)

```
fx, fy    — focal lengths (pixels)
cx, cy    — principal point (pixels)
baseline  — stereo baseline (mm)
```

Use these to reproject depth to 3D or to fuse multiple camera point clouds into a common reference frame.

---

*ZED Multi-Camera Network Streamer · ZED SDK 4.x · Jetson Orin + NVIDIA Thor · May 2026*
