#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <string>
#include <vector>

#include "ninja_robot/config/Config.hpp"

namespace ninja_robot {

class EdgeTTSClient {
public:
    explicit EdgeTTSClient(const RobotConfig& cfg);
    ~EdgeTTSClient();

    // Synthesize text to MP3 bytes using Microsoft Edge Neural Female Voice
    // (cached to disk when cacheable=true for instant repeated greetings)
    bool synthesize_mp3(const std::string& text, std::vector<uint8_t>& out_mp3,
                        std::string& out_error, bool use_cache = true,
                        const std::string& voice_override = "");

    // Pre-resolves Edge TTS DNS and initializes TLS root store for fast synthesis
    void warmup();

private:
    struct CachedEndpoint {
        int family = 0;
        int socktype = 0;
        int protocol = 0;
        uint8_t addr_buf[128]{};
        size_t addr_len = 0;
    };

    bool fetch_from_edge_ws(const std::string& text, const std::string& voice_name,
                            std::vector<uint8_t>& out_mp3,
                            std::string& out_error, int& out_http_status,
                            std::string& out_server_date);

    static std::string generate_sec_ms_gec_v2(double clock_skew_sec);
    static std::string generate_muid();
    static std::string generate_uuid_hex();
    static std::string escape_xml(const std::string& text);
    static std::string sha256_hex(const std::string& data);

    const RobotConfig& cfg_;
    std::atomic<double> clock_skew_sec_{0.0};
    void* ssl_ctx_ = nullptr;
    void* ssl_session_ = nullptr;
    std::mutex dns_mu_;
    std::vector<CachedEndpoint> cached_addrs_;
    std::chrono::steady_clock::time_point dns_cached_at_{};
};

}  // namespace ninja_robot
