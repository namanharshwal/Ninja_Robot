#pragma once

#include <cstdint>
#include <functional>
#include <mutex>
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

    // Pre-warms TLS + HTTP/2 connection so the first voice turn is instant
    void warmup();
    void keepalive_if_idle();

    bool transcribe_wav(const std::vector<uint8_t>& wav_bytes,
                        std::string& out_text,
                        std::string& out_error);

    bool chat_reply_streaming(const std::vector<ChatMessage>& history,
                              const std::string& active_user_name,
                              const std::string& user_memory_facts,
                              const std::string& situation_context,
                              const std::string& user_message,
                              const std::string& preferred_lang,
                              std::function<void(const std::string& sentence, const std::string& lang)> on_sentence,
                              std::string& out_spoken_text,
                              std::vector<std::string>& out_commands,
                              std::string& out_lang,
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
    static void configure_persistent_curl(void* curl_handle, long timeout_sec);

    const RobotConfig& cfg_;
    std::mutex stt_mu_;
    std::mutex chat_mu_;
    void* stt_curl_ = nullptr;
    void* chat_curl_ = nullptr;
};

}  // namespace ninja_robot
