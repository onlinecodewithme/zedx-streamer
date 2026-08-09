#!/usr/bin/env bash
# ─────────────────────────────────────────────────────────────────────────────
#  ZED → RTSP bridge — start/stop/status
#
#  Connects to a zed_sender on the robot/Jetson and re-publishes its streams as
#  standard RTSP/H.264 on this host. Does not build the binary — run build.sh
#  (or the CMake steps in README.md) first.
#
#  Usage:
#    ./start.sh                 build (if needed) + start in the background
#    ./start.sh --fg            run in the foreground (Ctrl+C to stop)
#    ./start.sh --status        report whether it's running
#    ./start.sh --stop          stop it
#    ./start.sh --sender IP     ZED sender host (default: 192.168.1.110)
#    ./start.sh --ports "a,b"   sender base ports, comma-separated
#                                (default: 30000,30002,30004,30006 — 4 cameras)
#    ./start.sh --rtsp-port N   RTSP listen port (default: 8555 —
#                                8554 is already used by xavier-uav-bridge)
#    ./start.sh --bitrate KBPS  H.264 bitrate per camera (default: 4000)
#    ./start.sh --fps N         target framerate (default: 30)
# ─────────────────────────────────────────────────────────────────────────────
set -Eeuo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BUILD_DIR="$ROOT/build"
BIN="$BUILD_DIR/zed_rtsp_bridge"
LOG_DIR="$ROOT/../logs"
LOG_FILE="$LOG_DIR/zed-rtsp-bridge.log"
PID_FILE="$ROOT/.zed-rtsp-bridge.pid"

GREEN=$'\033[0;32m'; YELLOW=$'\033[1;33m'; RED=$'\033[0;31m'
CYAN=$'\033[0;36m'; RESET=$'\033[0m'
log()  { echo "${CYAN}[rtsp-bridge]${RESET} $*"; }
ok()   { echo "${GREEN}[ok]${RESET}    $*"; }
warn() { echo "${YELLOW}[warn]${RESET}  $*"; }
err()  { echo "${RED}[error]${RESET} $*" >&2; }

# ── Defaults ─────────────────────────────────────────────────────────────────
SENDER_IP="192.168.1.110"
SENDER_PORTS="30000,30002,30004,30006"
RTSP_PORT=8555   # not 8554 — that's already bound by xavier-uav-bridge
BITRATE=4000
FPS=30
FOREGROUND=0
MODE="run"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --sender)     SENDER_IP="$2"; shift ;;
    --ports)      SENDER_PORTS="$2"; shift ;;
    --rtsp-port)  RTSP_PORT="$2"; shift ;;
    --bitrate)    BITRATE="$2"; shift ;;
    --fps)        FPS="$2"; shift ;;
    --fg)         FOREGROUND=1 ;;
    --status)     MODE="status" ;;
    --stop)       MODE="stop" ;;
    -h|--help)    sed -n '2,22p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
    *)            err "unknown option: $1"; exit 2 ;;
  esac
  shift
done

port_pid() { lsof -ti:"$1" 2>/dev/null | sort -u | tr '\n' ' ' | sed 's/ $//' || true; }
running_pid() { [[ -f "$PID_FILE" ]] && kill -0 "$(cat "$PID_FILE")" 2>/dev/null && cat "$PID_FILE" || true; }

# ── --status / --stop ────────────────────────────────────────────────────────
if [[ "$MODE" == "status" ]]; then
  pid="$(running_pid)"
  if [[ -n "$pid" ]]; then ok "running (pid $pid), rtsp-port $RTSP_PORT"
  else log "not running"; fi
  exit 0
fi

if [[ "$MODE" == "stop" ]]; then
  pid="$(running_pid)"
  if [[ -z "$pid" ]]; then log "not running"; exit 0; fi
  kill "$pid" 2>/dev/null || true
  for _ in 1 2 3 4 5 6 7 8 9 10; do kill -0 "$pid" 2>/dev/null || break; sleep 0.3; done
  kill -0 "$pid" 2>/dev/null && kill -9 "$pid" 2>/dev/null || true
  rm -f "$PID_FILE"
  ok "stopped"
  exit 0
fi

# ── Preflight ────────────────────────────────────────────────────────────────
if [[ -n "$(running_pid)" ]]; then
  err "already running (pid $(running_pid)) — use --stop first, or --status"
  exit 1
fi

if [[ ! -x "$BIN" ]]; then
  log "binary not found — building"
  mkdir -p "$BUILD_DIR"
  ( cd "$BUILD_DIR" && cmake .. -DCMAKE_BUILD_TYPE=Release && make -j"$(nproc)" )
  [[ -x "$BIN" ]] || { err "build finished but $BIN is still missing"; exit 1; }
fi

existing="$(port_pid "$RTSP_PORT")"
if [[ -n "$existing" ]]; then
  err "port $RTSP_PORT is already in use by PID $existing — pick another with --rtsp-port"
  [[ "$RTSP_PORT" == "8554" ]] && err "8554 is xavier-uav-bridge's RTSP port; this bridge defaults to 8555 to avoid it"
  exit 1
fi

if ! ping -c1 -W2 "$SENDER_IP" >/dev/null 2>&1; then
  warn "$SENDER_IP does not respond to ping — the bridge will keep retrying, but check the sender is running"
fi

mkdir -p "$LOG_DIR"
IFS=',' read -r -a ports <<< "$SENDER_PORTS"
endpoints=()
for p in "${ports[@]}"; do endpoints+=("${SENDER_IP}:${p}"); done

log "sender    : ${SENDER_IP} (${#endpoints[@]} camera port(s): ${SENDER_PORTS})"
log "rtsp-port : $RTSP_PORT"
log "bitrate   : ${BITRATE} kbps · fps: $FPS"

CMD=("$BIN" --rtsp-port "$RTSP_PORT" --bitrate "$BITRATE" --fps "$FPS" "${endpoints[@]}")

if [[ "$FOREGROUND" == "1" ]]; then
  log "running in foreground — Ctrl+C to stop"
  exec "${CMD[@]}"
fi

nohup "${CMD[@]}" > "$LOG_FILE" 2>&1 &
pid=$!
echo "$pid" > "$PID_FILE"

sleep 2
if ! kill -0 "$pid" 2>/dev/null; then
  err "exited immediately — see $LOG_FILE"
  tail -n 20 "$LOG_FILE" | sed 's/^/  /'
  rm -f "$PID_FILE"
  exit 1
fi

ok "started (pid $pid)"
echo
for i in "${!ports[@]}"; do
  echo "  rtsp://<this-host>:${RTSP_PORT}/cam${i}   ← ${SENDER_IP}:${ports[$i]}"
done
echo
log "logs: $LOG_FILE"
log "stop with: ./start.sh --stop"
