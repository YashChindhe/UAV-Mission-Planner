#pragma once

#include <string>

namespace uav {

// Lightweight POSIX-socket HTTP client for local Ollama (host.docker.internal:11434)
// Returns the raw SLM response text, or std::string{} if Ollama is unreachable.
std::string query_local_slm(
    const std::string& prompt,
    const std::string& host = "host.docker.internal",
    int port = 11434,
    const std::string& model = "qwen2.5:3b"
);

}  // namespace uav
