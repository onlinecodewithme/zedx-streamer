# ZED → RTSP Bridge

A lightweight C++ service that **receives ZED SDK camera streams** and **re-publishes them as standard RTSP/H.264** — viewable by any RTSP client (VLC, FFmpeg, GStreamer, OBS, etc.) without needing the ZED SDK.

## Architecture

```
               JETSON (robot)                          WORKSTATION (Thor)
  ┌───────────────────────────────┐        ┌─────────────────────────────────────────┐
  │  ZED Sender (unchanged)      │        │  zed_rtsp_bridge                        │
  │  Ports: 30000–30006          │───────▶│  Receives ZED streams via SDK           │
  │  H.265 / UDP (proprietary)   │  net   │  Re-encodes to H.264                   │
  └───────────────────────────────┘        │  Serves standard RTSP on :8554         │
                                           │                                         │
                                           │  rtsp://workstation:8554/cam0           │
                                           │  rtsp://workstation:8554/cam1           │
                                           │  rtsp://workstation:8554/cam2           │
                                           │  rtsp://workstation:8554/cam3           │
                                           └──────────┬──────────────────────────────┘
                                                      │
                                              ┌───────┴───────┐
                                              │  Any RTSP     │
                                              │  Client       │
                                              │  VLC / FFmpeg  │
                                              │  OBS / Web    │
                                              └───────────────┘
```

## Prerequisites (Workstation)

### 1. ZED SDK 5.0.x

Download and install from [stereolabs.com/developers/release](https://www.stereolabs.com/developers/release).
Match the major version (5.0) with the sender. No physical camera required on the workstation.

### 2. CUDA

Installed automatically with the ZED SDK. Ensure your NVIDIA driver is up to date.

### 3. GStreamer + RTSP Server

```bash
# Ubuntu 22.04 / 24.04
sudo apt update
sudo apt install -y \
    libgstreamer1.0-dev \
    libgstreamer-plugins-base1.0-dev \
    libgstreamer-plugins-bad1.0-dev \
    libgstrtspserver-1.0-dev \
    gstreamer1.0-plugins-base \
    gstreamer1.0-plugins-good \
    gstreamer1.0-plugins-bad \
    gstreamer1.0-plugins-ugly
```

### 4. H.264 Encoder (one of these)

| Encoder | Package | Type | Recommended |
|---------|---------|------|-------------|
| `nvh264enc` | `gstreamer1.0-plugins-bad` | NVIDIA GPU hardware | ✅ Yes |
| `x264enc` | `gstreamer1.0-plugins-ugly` | CPU software | Fallback |

The bridge auto-detects the best available encoder at startup.

Verify encoder availability:
```bash
# Check for NVIDIA hardware encoder
gst-inspect-1.0 nvh264enc

# Check for software encoder (fallback)
gst-inspect-1.0 x264enc
```

### 5. Build Tools

```bash
sudo apt install -y cmake build-essential pkg-config
```

## Building

```bash
cd rtsp-bridge
mkdir -p build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release
make -j$(nproc)
```

The binary `zed_rtsp_bridge` will be created in the `build/` directory.

## Usage

### Basic Usage

```bash
# Single camera
./zed_rtsp_bridge 192.168.1.110:30000

# All 4 cameras
./zed_rtsp_bridge 192.168.1.110:30000 192.168.1.110:30002 192.168.1.110:30004 192.168.1.110:30006
```

### With Options

```bash
./zed_rtsp_bridge \
    --rtsp-port 8554 \
    --bitrate 6000 \
    --fps 30 \
    192.168.1.110:30000 \
    192.168.1.110:30002 \
    192.168.1.110:30004 \
    192.168.1.110:30006
```

### Options

| Option | Default | Description |
|--------|---------|-------------|
| `--rtsp-port <port>` | `8554` | RTSP server listen port |
| `--bitrate <kbps>` | `4000` | H.264 encode bitrate per camera |
| `--fps <n>` | `30` | Target framerate |
| `--help` | — | Show usage |

### RTSP Stream URLs

After launching, streams are available at:

```
rtsp://<workstation-ip>:8554/cam0    ← Camera 0 (sender port 30000)
rtsp://<workstation-ip>:8554/cam1    ← Camera 1 (sender port 30002)
rtsp://<workstation-ip>:8554/cam2    ← Camera 2 (sender port 30004)
rtsp://<workstation-ip>:8554/cam3    ← Camera 3 (sender port 30006)
```

## Viewing the Streams

### VLC

```bash
vlc rtsp://workstation-ip:8554/cam0
```

### FFmpeg

```bash
# Play with ffplay
ffplay rtsp://workstation-ip:8554/cam0

# Record to file
ffmpeg -i rtsp://workstation-ip:8554/cam0 -c copy output.mp4
```

### GStreamer

```bash
gst-launch-1.0 rtspsrc location=rtsp://workstation-ip:8554/cam0 latency=100 \
    ! rtph264depay ! avdec_h264 ! videoconvert ! autovideosink
```

### OBS Studio

1. Add Source → **Media Source**
2. Uncheck "Local File"
3. Input: `rtsp://workstation-ip:8554/cam0`

### Python (OpenCV)

```python
import cv2

cap = cv2.VideoCapture("rtsp://workstation-ip:8554/cam0")
while True:
    ret, frame = cap.read()
    if not ret:
        break
    cv2.imshow("ZED Camera", frame)
    if cv2.waitKey(1) & 0xFF == ord('q'):
        break
cap.release()
```

### Web Browser / Next.js

RTSP cannot be played directly in browsers. Use one of these approaches:

1. **WebRTC gateway** (e.g., [MediaMTX](https://github.com/bluenviern/mediamtx)) to convert RTSP → WebRTC
2. **HLS conversion** via FFmpeg: `ffmpeg -i rtsp://... -f hls -hls_time 1 stream.m3u8`
3. **WebSocket + MJPEG proxy** for lowest complexity

## Running as a systemd Service

### 1. Copy the service file

```bash
sudo cp zed-rtsp-bridge.service /etc/systemd/system/
```

### 2. Edit the service to match your setup

```bash
sudo nano /etc/systemd/system/zed-rtsp-bridge.service
```

Update the `ExecStart` line with your sender IP and ports.

### 3. Enable and start

```bash
sudo systemctl daemon-reload
sudo systemctl enable zed-rtsp-bridge
sudo systemctl start zed-rtsp-bridge
```

### 4. Check status and logs

```bash
sudo systemctl status zed-rtsp-bridge
journalctl -u zed-rtsp-bridge -f
```

## How It Works

1. **Receives** ZED SDK streams via `sl::Camera::setFromStream()` — one thread per camera
2. **Grabs** left stereo images as BGRA frames at the configured FPS
3. **Pushes** frames into GStreamer `appsrc` elements (thread-safe, mutex-protected)
4. **Encodes** to H.264 via hardware (NVENC) or software (x264) encoder
5. **Serves** via `gst-rtsp-server` — standard RTSP that any client can consume

The pipeline is **lazy end to end**: each camera only connects to the ZED sender
when the first RTSP client requests its mount, and disconnects entirely — no
grabbing, no network traffic from the sender — once the last client for that
mount leaves. A `--rtsp-port` with 4 camera endpoints registered but nobody
watching costs zero bandwidth; connecting to one mount costs bandwidth for that
one camera only, never the other three.

Expect a short delay (typically well under a second — a ZED SDK stream handshake)
between a client requesting a mount and video actually arriving, since that is
when the connection to the sender is made.

## Coexistence with Other ZED Applications

The ZED SDK sender supports **multiple simultaneous receivers**. You can run:
- This RTSP bridge (for visualization)
- Your other ZED SDK applications (for depth, tracking, etc.)

Both connect to the same sender ports independently.

## Troubleshooting

| Problem | Solution |
|---------|----------|
| `Failed to connect` | Ensure the sender is running and reachable. Check firewall rules for UDP ports 30000–30006. |
| `No H.264 encoder found` | Install `gstreamer1.0-plugins-ugly` (x264) or `gstreamer1.0-plugins-bad` (nvh264enc). |
| High CPU usage | Use `nvh264enc` (hardware) instead of `x264enc` (software). |
| High latency | Lower `--bitrate`, ensure network bandwidth is sufficient, use `nvh264enc`. |
| Black frames in VLC | Wait a few seconds for keyframe. Try increasing bitrate. |
| `RTSP connection refused` | Check `--rtsp-port` is not blocked by firewall. Default is `8554`. |

## Performance Notes

- **NVENC (nvh264enc)**: Negligible CPU usage, ~5% GPU per camera. Recommended.
- **x264enc**: ~15–25% CPU per camera at 1920×1200@30fps. Use `ultrafast` preset (default).
- **Memory**: ~200 MB per camera (ZED SDK decode buffers + GStreamer pipeline).
- **Network**: At 4000 kbps bitrate, each camera uses ~0.5 MB/s outbound RTSP bandwidth.
