#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <iostream>
#include <mutex>
#include <queue>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "uav/orchestrator.hpp"
#include "uav/slm_client.hpp"

namespace {

std::mutex g_mtx;
std::condition_variable g_cv;
std::queue<std::string> g_sse_queue;
std::atomic<bool> g_running{false};
std::atomic<long long> g_fault_until_ms{0};

long long now_ms() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

void push_sse(const std::string& json_payload) {
    {
        std::lock_guard<std::mutex> lk(g_mtx);
        g_sse_queue.push(json_payload);
    }
    g_cv.notify_all();
}

std::string json_escape(const std::string& s) {
    std::string out;
    for (char c : s) {
        if (c == '"') out += "\\\"";
        else if (c == '\\') out += "\\\\";
        else if (c == '\n') out += " ";
        else out += c;
    }
    return out;
}

std::vector<uav::Vec3> parse_waypoints_json(const std::string& body) {
    std::vector<uav::Vec3> out;
    auto pos = body.find("\"waypoints_ned\"");
    if (pos == std::string::npos) return out;
    auto arr_start = body.find('[', pos);
    if (arr_start == std::string::npos) return out;

    size_t i = arr_start + 1;
    while (i < body.size()) {
        if (body[i] == ']') break;
        if (body[i] == '[') {
            auto end = body.find(']', i);
            if (end == std::string::npos) break;
            std::string inner = body.substr(i + 1, end - i - 1);
            std::stringstream ss(inner);
            double n = 0, e = 0, d = -5.0;
            char c;
            if (ss >> n >> c >> e) {
                if (ss >> c >> d) {}
                out.push_back({n, e, d});
            }
            i = end + 1;
        } else {
            ++i;
        }
    }
    return out;
}

std::vector<uav::Polygon2D> parse_nfzs_json(const std::string& body) {
    std::vector<uav::Polygon2D> out;
    auto pos = body.find("\"nfz_polygons\"");
    if (pos == std::string::npos) return out;
    auto arr_start = body.find('[', pos);
    if (arr_start == std::string::npos) return out;

    int depth = 0;
    uav::Polygon2D current_poly;
    for (size_t i = arr_start; i < body.size(); ++i) {
        if (body[i] == '[') {
            ++depth;
            if (depth == 2) current_poly.clear();
            if (depth == 3) {
                auto end = body.find(']', i);
                if (end == std::string::npos) break;
                std::stringstream ss(body.substr(i + 1, end - i - 1));
                double n = 0, e = 0;
                char c;
                if (ss >> n >> c >> e) current_poly.push_back({n, e});
                i = end;
                --depth;
            }
        } else if (body[i] == ']') {
            if (depth == 2 && current_poly.size() >= 3) out.push_back(current_poly);
            --depth;
            if (depth <= 0) break;
        }
    }
    return out;
}

void run_mission_thread(std::vector<uav::Vec3> waypoints, std::vector<uav::Polygon2D> nfzs) {
    g_running = true;
    uav::AgentOrchestrator orch;
    if (waypoints.empty()) {
        waypoints = {{0.0, 0.0, -5.0}, {12.0, 0.0, -5.0}, {12.0, 12.0, -5.0},
                     {0.0, 12.0, -5.0}, {0.0, 0.0, -5.0}};
    }

    uav::Vec3 pos{0.0, 0.0, 0.0};
    uav::MissionMode mode = uav::MissionMode::TAKEOFF;
    size_t wp_idx = 0;

    for (int step = 0; step < 120; ++step) {
        const bool frame_drop = now_ms() < g_fault_until_ms.load();
        uav::WorldState world;
        world.timestamp_ms = static_cast<uint64_t>(step * 250);
        world.position_ned = pos;
        world.battery_pct = std::max(10.0, 95.0 - step * 0.6);
        world.heartbeat_age_ms = 25;
        world.frame_drop_active = frame_drop;
        world.current_mode = mode;

        auto res = orch.step(world, waypoints, wp_idx, nfzs);
        wp_idx = res.next_waypoint_idx;
        mode = res.command.mode;

        for (size_t i = 0; i < 3; ++i) {
            pos[i] += 0.5 * (res.command.setpoint_ned[i] - pos[i]);
        }

        std::ostringstream oss;
        oss << "{\"type\":\"agent_step\",\"sim_mode\":\"CPP20_ONBOARD\",\"step\":" << step
            << ",\"bingo_fuel_pct\":" << res.bingo_fuel_pct
            << ",\"world\":{\"position_ned\":[" << world.position_ned[0] << ","
            << world.position_ned[1] << "," << world.position_ned[2] << "]"
            << ",\"battery_pct\":" << world.battery_pct
            << ",\"frame_drop_active\":" << (frame_drop ? "true" : "false")
            << ",\"current_mode\":\"" << uav::to_string(world.current_mode) << "\"}"
            << ",\"command\":{\"mode\":\"" << uav::to_string(res.command.mode)
            << "\",\"setpoint_ned\":[" << res.command.setpoint_ned[0] << ","
            << res.command.setpoint_ned[1] << "," << res.command.setpoint_ned[2] << "]}"
            << ",\"reasoning_log\":[";
        for (size_t i = 0; i < res.reasoning_log.size(); ++i) {
            if (i > 0) oss << ",";
            oss << "\"" << json_escape(res.reasoning_log[i]) << "\"";
        }
        oss << "]}";
        push_sse(oss.str());

        if (mode == uav::MissionMode::LAND) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(250));
    }
    g_running = false;
}

void handle_client(int client_fd) {
    char buf[4096];
    ssize_t n = recv(client_fd, buf, sizeof(buf) - 1, 0);
    if (n <= 0) {
        close(client_fd);
        return;
    }
    buf[n] = '\0';
    std::string req(buf);

    const std::string cors =
        "Access-Control-Allow-Origin: *\r\n"
        "Access-Control-Allow-Methods: GET, POST, OPTIONS\r\n"
        "Access-Control-Allow-Headers: Content-Type\r\n";

    if (req.rfind("OPTIONS ", 0) == 0) {
        std::string resp = "HTTP/1.1 204 No Content\r\n" + cors + "\r\n";
        send(client_fd, resp.c_str(), resp.size(), 0);
        close(client_fd);
        return;
    }

    if (req.find("GET /api/health") != std::string::npos) {
        std::string body = "{\"status\":\"ok\",\"runtime\":\"cpp20_onboard\"}";
        std::string resp = "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n" +
                           cors + "Content-Length: " + std::to_string(body.size()) +
                           "\r\n\r\n" + body;
        send(client_fd, resp.c_str(), resp.size(), 0);
        close(client_fd);
        return;
    }

    if (req.find("POST /api/missions/parse_intent") != std::string::npos) {
        std::string body_in = req;
        auto sep = req.find("\r\n\r\n");
        if (sep != std::string::npos) body_in = req.substr(sep + 4);

        std::string slm_resp = uav::query_local_slm(
            "Return ONLY valid JSON with keys waypoints_ned (4-5 [N,E,D] floats, D=-5), "
            "nfz_polygons (list of 4-corner [N,E] polygons), and summary (string). "
            "Example for '12m square, avoid NFZ (4..8, 4..8)': "
            "{\"waypoints_ned\":[[0,0,-5],[12,0,-5],[12,12,-5],[0,12,-5],[0,0,-5]],"
            "\"nfz_polygons\":[[[4,4],[8,4],[8,8],[4,8]]],"
            "\"summary\":\"12m square avoiding central NFZ\"}. "
            "Now convert: " + body_in);

        // Unescape \" and \n from Ollama response string
        std::string unescaped;
        for (size_t i = 0; i < slm_resp.size(); ++i) {
            if (slm_resp[i] == '\\' && i + 1 < slm_resp.size()) {
                if (slm_resp[i + 1] == '"') {
                    unescaped += '"';
                    ++i;
                } else if (slm_resp[i + 1] == 'n' || slm_resp[i + 1] == 'r' || slm_resp[i + 1] == 't') {
                    unescaped += ' ';
                    ++i;
                } else {
                    unescaped += slm_resp[i];
                }
            } else {
                unescaped += slm_resp[i];
            }
        }

        auto jstart = unescaped.find('{');
        auto jend = unescaped.rfind('}');
        std::string body;
        if (jstart != std::string::npos && jend != std::string::npos && jend > jstart &&
            unescaped.find("waypoints_ned") != std::string::npos) {
            std::string json_obj = unescaped.substr(jstart, jend - jstart + 1);
            // Inject "used_llm":true before closing brace
            body = json_obj.substr(0, json_obj.size() - 1) + ",\"used_llm\":true}";
        } else {
            body =
                "{\"waypoints_ned\":[[0,0,-5],[12,0,-5],[12,12,-5],[0,12,-5],[0,0,-5]],"
                "\"nfz_polygons\":[[[4,4],[8,4],[8,8],[4,8]]],"
                "\"summary\":\"Fallback: Tactical recon square avoiding central NFZ.\","
                "\"used_llm\":false}";
        }
        std::string resp = "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n" +
                           cors + "Content-Length: " + std::to_string(body.size()) +
                           "\r\n\r\n" + body;
        send(client_fd, resp.c_str(), resp.size(), 0);
        close(client_fd);
        return;
    }

    if (req.find("POST /api/missions/start") != std::string::npos) {
        std::string body_in = req;
        auto sep = req.find("\r\n\r\n");
        if (sep != std::string::npos) body_in = req.substr(sep + 4);
        auto wps = parse_waypoints_json(body_in);
        auto nfzs = parse_nfzs_json(body_in);
        if (!g_running.load()) {
            std::thread(run_mission_thread, std::move(wps), std::move(nfzs)).detach();
        }
        std::string body = "{\"trial_id\":\"cpp20-trial\",\"scenario_id\":\"tactical_nfz\"}";
        std::string resp = "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n" +
                           cors + "Content-Length: " + std::to_string(body.size()) +
                           "\r\n\r\n" + body;
        send(client_fd, resp.c_str(), resp.size(), 0);
        close(client_fd);
        return;
    }

    if (req.find("POST /api/faults/inject") != std::string::npos) {
        g_fault_until_ms = now_ms() + 1000;
        push_sse("{\"type\":\"fault_injected\",\"duration_s\":1.0}");
        std::string body = "{\"status\":\"injected\",\"duration_s\":1.0}";
        std::string resp = "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n" +
                           cors + "Content-Length: " + std::to_string(body.size()) +
                           "\r\n\r\n" + body;
        send(client_fd, resp.c_str(), resp.size(), 0);
        close(client_fd);
        return;
    }

    if (req.find("GET /api/stream") != std::string::npos) {
        std::string hdr =
            "HTTP/1.1 200 OK\r\nContent-Type: text/event-stream\r\n"
            "Cache-Control: no-cache\r\nConnection: keep-alive\r\n" +
            cors + "\r\n";
        send(client_fd, hdr.c_str(), hdr.size(), 0);
        while (true) {
            std::string payload;
            {
                std::unique_lock<std::mutex> lk(g_mtx);
                g_cv.wait(lk, [] { return !g_sse_queue.empty(); });
                payload = g_sse_queue.front();
                g_sse_queue.pop();
            }
            std::string frame = "data: " + payload + "\n\n";
            if (send(client_fd, frame.c_str(), frame.size(), MSG_NOSIGNAL) <= 0) {
                break;
            }
        }
        close(client_fd);
        return;
    }

    std::string resp = "HTTP/1.1 404 Not Found\r\n" + cors + "Content-Length: 0\r\n\r\n";
    send(client_fd, resp.c_str(), resp.size(), 0);
    close(client_fd);
}

}  // namespace

int main() {
    int server_fd = socket(AF_INET, SOCK_STREAM, 0);
    int opt = 1;
    setsockopt(server_fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = INADDR_ANY;
    addr.sin_port = htons(8000);

    if (bind(server_fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
        std::cerr << "Failed to bind port 8000\n";
        return 1;
    }
    listen(server_fd, 16);
    std::cout << "[uav_onboard C++20] HTTP/SSE server listening on :8000\n";

    while (true) {
        int client_fd = accept(server_fd, nullptr, nullptr);
        if (client_fd >= 0) {
            std::thread(handle_client, client_fd).detach();
        }
    }
    return 0;
}
