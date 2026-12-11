#include "uav/slm_client.hpp"
#include <array>
#include <cstdio>
#include <memory>

namespace uav {

namespace {
std::string json_esc(const std::string& s) {
    std::string out;
    for (char c : s) {
        if (c == '"') out += "\\\"";
        else if (c == '\\') out += "\\\\";
        else if (c == '\n') out += " ";
        else if (c == '\'') out += "'\\''";
        else out += c;
    }
    return out;
}
}  // namespace

std::string query_local_slm(
    const std::string& prompt,
    const std::string& host,
    int port,
    const std::string& model
) {
    std::string body = "{\"model\":\"" + json_esc(model) +
                       "\",\"prompt\":\"" + json_esc(prompt) +
                       "\",\"stream\":false}";

    std::string cmd = "curl -s --max-time 15 -X POST http://" + host + ":" +
                      std::to_string(port) + "/api/generate -H 'Content-Type: application/json' -d '" +
                      body + "'";

    std::unique_ptr<FILE, decltype(&pclose)> pipe(popen(cmd.c_str(), "r"), pclose);
    if (!pipe) return {};

    std::string raw;
    std::array<char, 1024> buf{};
    while (fgets(buf.data(), static_cast<int>(buf.size()), pipe.get()) != nullptr) {
        raw += buf.data();
    }

    const std::string key = "\"response\":\"";
    auto pos = raw.find(key);
    if (pos == std::string::npos) return {};
    pos += key.size();
    std::string out;
    for (size_t i = pos; i < raw.size(); ++i) {
        if (raw[i] == '"' && raw[i - 1] != '\\') break;
        out += raw[i];
    }
    return out;
}

}  // namespace uav
