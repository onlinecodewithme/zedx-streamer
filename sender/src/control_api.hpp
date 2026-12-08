///////////////////////////////////////////////////////////////////////////
//
// Control API — HTTP + WebSocket remote control for the sender.
//
// HTTP (JSON):
//   GET  /api/health                  liveness, never needs a token
//   GET  /api/status                  per-camera state, fps, counters
//   POST /api/cameras/restart         restart all cameras
//   POST /api/cameras/{n}/restart     restart camera n
//   POST /api/service/restart         exit the process; systemd restarts it
//
// WebSocket:  ws://<host>:<port>/ws
//   Server → client: {"topic":"status"|"event"|"reply", "time":<unix ms>, "data":{...}}
//   Client → server: {"op":"restart","camera":"all"|<n>}  {"op":"status"}
//                    {"op":"restart_service"}  {"op":"ping"}   (optional "id" is echoed)
//
// Auth: if a token is configured, send "Authorization: Bearer <token>"
// or append "?token=<token>" to the URL (browsers can't set WS headers).
//
// Everything runs on one internal I/O thread; publish() is thread-safe and
// never blocks the caller.
//
///////////////////////////////////////////////////////////////////////////
#pragma once

#include <functional>
#include <memory>
#include <string>

#include <nlohmann/json.hpp>

struct ControlApiHooks
{
    std::function<nlohmann::json()>        status;          // full status document (must be fast)
    std::function<bool(int camera)>         restartCamera;   // -1 = all; false = no such camera
    std::function<void()>                   restartProcess;  // called after the reply is sent
    std::function<void(const std::string&)> log;
};

class ControlApi
{
public:
    ControlApi(int port, std::string token, ControlApiHooks hooks);
    ~ControlApi();

    bool start();   // false if the port can't be bound
    void stop();

    // Send {"topic":topic,"data":payload} to every connected WebSocket client.
    void publish(const std::string& topic, nlohmann::json payload);

    struct Impl;
private:
    std::unique_ptr<Impl> d;
};
