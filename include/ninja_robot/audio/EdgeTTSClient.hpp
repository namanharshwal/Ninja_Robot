#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "ninja_robot/config/Config.hpp"

namespace ninja_robot {

class EdgeTTSClient {
public:
    explicit EdgeTTSClient(const RobotConfig& cfg);

    // Synthesize text to MP3 bytes using Microsoft Edge Neural Female Voice
    // (cached to disk when cacheable=true for instant repeated greetings)
    bool synthesize_mp3(const std::string& text, std::vector<uint8_t>& out_mp3,
                        std::string& out_error, bool use_cache = true,
                        const std::string& voice_override = "");

private:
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
    double clock_skew_sec_ = 0.0;
};

}  // namespace ninja_robot
