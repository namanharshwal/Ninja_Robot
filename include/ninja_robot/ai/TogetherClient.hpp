#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "ninja_robot/config/Config.hpp"

namespace ninja_robot {

struct ChatMessage {
    std::string role;
    std::string content;
};

class TogetherClient {
public:
    explicit TogetherClient(const RobotConfig& cfg);
    ~TogetherClient();

    bool transcribe_wav(const std::vector<uint8_t>& wav_bytes,
                        std::string& out_text,
                        std::string& out_error);

    bool chat_reply(const std::vector<ChatMessage>& history,
                    const std::string& active_user_name,
                    const std::string& user_message,
                    const std::string& preferred_lang,
                    std::string& out_spoken_text,
                    std::vector<std::string>& out_commands,
                    std::string& out_lang,
                    std::string& out_error);

private:
    static std::string strip_and_extract_commands(const std::string& raw,
                                                  std::vector<std::string>& out_commands,
                                                  std::string& out_lang);

    const RobotConfig& cfg_;
};

}  // namespace ninja_robot
