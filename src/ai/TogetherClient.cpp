#include "ninja_robot/ai/TogetherClient.hpp"

#include <algorithm>
#include <cctype>
#include <curl/curl.h>
#include <iostream>
#include <nlohmann/json.hpp>
#include <regex>

namespace ninja_robot {
namespace {

size_t write_cb(void* contents, size_t size, size_t nmemb, void* userp) {
    auto* str = static_cast<std::string*>(userp);
    str->append(static_cast<const char*>(contents), size * nmemb);
    return size * nmemb;
}

bool is_whisper_hallucination(const std::string& text) {
    std::string low = text;
    std::transform(low.begin(), low.end(), low.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    while (!low.empty() && (std::isspace(static_cast<unsigned char>(low.back())) ||
                            low.back() == '.' || low.back() == '!')) {
        low.pop_back();
    }
    while (!low.empty() && std::isspace(static_cast<unsigned char>(low.front()))) {
        low.erase(low.begin());
    }
    if (low.size() <= 1) return true;
    static const char* kNoisePhrases[] = {
        "thank you", "thanks for watching", "you", "bye", "mbc", "amara.org",
        "subtitles by", "thank you for watching", "silence", "music"
    };
    for (const char* p : kNoisePhrases) {
        if (low == p) return true;
    }
    return false;
}

}  // namespace

TogetherClient::TogetherClient(const RobotConfig& cfg) : cfg_(cfg) {
    curl_global_init(CURL_GLOBAL_DEFAULT);
}

TogetherClient::~TogetherClient() = default;

bool TogetherClient::transcribe_wav(const std::vector<uint8_t>& wav_bytes,
                                    std::string& out_text,
                                    std::string& out_error) {
    out_text.clear();
    if (cfg_.together_api_key.empty()) {
        out_error = "TOGETHER_API_KEY is not configured";
        return false;
    }
    if (wav_bytes.size() <= 44) {
        out_error = "Audio buffer empty";
        return false;
    }

    CURL* curl = curl_easy_init();
    if (!curl) {
        out_error = "curl_easy_init failed";
        return false;
    }

    std::string response;
    curl_slist* headers = nullptr;
    const std::string auth = "Authorization: Bearer " + cfg_.together_api_key;
    headers = curl_slist_append(headers, auth.c_str());

    curl_mime* mime = curl_mime_init(curl);
    curl_mimepart* part_file = curl_mime_addpart(mime);
    curl_mime_name(part_file, "file");
    curl_mime_filename(part_file, "speech.wav");
    curl_mime_type(part_file, "audio/wav");
    curl_mime_data(part_file, reinterpret_cast<const char*>(wav_bytes.data()), wav_bytes.size());

    curl_mimepart* part_model = curl_mime_addpart(mime);
    curl_mime_name(part_model, "model");
    curl_mime_data(part_model, cfg_.together_stt_model.c_str(), CURL_ZERO_TERMINATED);

    curl_easy_setopt(curl, CURLOPT_URL, "https://api.together.xyz/v1/audio/transcriptions");
    curl_easy_setopt(curl, CURLOPT_USERAGENT, "NinjaRobot/1.0");
    curl_easy_setopt(curl, CURLOPT_HTTPHEADER, headers);
    curl_easy_setopt(curl, CURLOPT_MIMEPOST, mime);
    curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, write_cb);
    curl_easy_setopt(curl, CURLOPT_WRITEDATA, &response);
    curl_easy_setopt(curl, CURLOPT_TIMEOUT, 18L);

    CURLcode res = curl_easy_perform(curl);
    long http_code = 0;
    curl_easy_getinfo(curl, CURLINFO_RESPONSE_CODE, &http_code);

    curl_mime_free(mime);
    curl_slist_free_all(headers);
    curl_easy_cleanup(curl);

    if (res != CURLE_OK) {
        out_error = curl_easy_strerror(res);
        return false;
    }
    if (http_code < 200 || http_code >= 300) {
        out_error = "Together STT HTTP " + std::to_string(http_code) + ": " + response;
        return false;
    }

    try {
        auto j = nlohmann::json::parse(response);
        out_text = j.value("text", "");
        if (is_whisper_hallucination(out_text)) {
            out_text.clear();
        }
        return true;
    } catch (const std::exception& ex) {
        out_error = std::string("STT JSON parse error: ") + ex.what();
        return false;
    }
}

std::string TogetherClient::strip_and_extract_commands(const std::string& raw,
                                                       std::vector<std::string>& out_commands) {
    static const std::regex cmd_re(R"(\[CMD:([A-Za-z0-9_]+)\])");
    std::smatch match;
    std::string remaining = raw;
    while (std::regex_search(remaining, match, cmd_re)) {
        out_commands.push_back(match[1].str());
        remaining = match.suffix().str();
    }
    std::string cleaned = std::regex_replace(raw, cmd_re, "");
    // Collapse whitespace
    while (!cleaned.empty() && std::isspace(static_cast<unsigned char>(cleaned.front()))) {
        cleaned.erase(cleaned.begin());
    }
    while (!cleaned.empty() && std::isspace(static_cast<unsigned char>(cleaned.back()))) {
        cleaned.pop_back();
    }
    return cleaned;
}

bool TogetherClient::chat_reply(const std::vector<ChatMessage>& history,
                                const std::string& active_user_name,
                                const std::string& user_message,
                                std::string& out_spoken_text,
                                std::vector<std::string>& out_commands,
                                std::string& out_error) {
    out_spoken_text.clear();
    out_commands.clear();
    if (cfg_.together_api_key.empty()) {
        out_error = "TOGETHER_API_KEY is not configured";
        return false;
    }

    std::string sys_prompt =
        "You are " + cfg_.robot_name +
        ", a warm, polite, intelligent female humanoid robot designed for schools and visitors. "
        "Speak naturally like a real human (never robotic), matching the user's language "
        "(Hindi, Hinglish, or English) in 1 to 3 crisp conversational sentences suitable for voice playback. "
        "CRITICAL: You are female — ALWAYS use feminine Hindi/Hinglish verb forms "
        "('main karti hoon', 'madad kar sakti hoon', 'bataungi'), NEVER masculine ('karta/sakta'). ";
    if (!active_user_name.empty()) {
        sys_prompt += "You visually recognize the person in front of you as '" + active_user_name +
                      "'. Address them respectfully by name when natural. ";
    }
    sys_prompt +=
        "If the user explicitly asks you to physically move or perform a hand gesture, append ONLY the matching tag(s) at the very end: "
        "[CMD:MOVE_FORWARD], [CMD:MOVE_BACKWARD], [CMD:MOVE_LEFT], [CMD:MOVE_RIGHT], [CMD:STOP], "
        "[CMD:GESTURE_HELLO], [CMD:GESTURE_NAMASTE], [CMD:GESTURE_WOW]. Do not invent tags otherwise.";

    nlohmann::json messages = nlohmann::json::array();
    messages.push_back({{"role", "system"}, {"content", sys_prompt}});
    for (const auto& m : history) {
        messages.push_back({{"role", m.role}, {"content", m.content}});
    }
    messages.push_back({{"role", "user"}, {"content", user_message}});

    nlohmann::json body = {
        {"model", cfg_.together_chat_model},
        {"messages", messages},
        {"max_tokens", 140},
        {"temperature", 0.7},
        {"chat_template_kwargs", {{"enable_thinking", false}}}
    };
    const std::string body_str = body.dump();

    CURL* curl = curl_easy_init();
    if (!curl) {
        out_error = "curl_easy_init failed";
        return false;
    }

    std::string response;
    curl_slist* headers = nullptr;
    const std::string auth = "Authorization: Bearer " + cfg_.together_api_key;
    headers = curl_slist_append(headers, auth.c_str());
    headers = curl_slist_append(headers, "Content-Type: application/json");

    curl_easy_setopt(curl, CURLOPT_URL, "https://api.together.xyz/v1/chat/completions");
    curl_easy_setopt(curl, CURLOPT_USERAGENT, "NinjaRobot/1.0");
    curl_easy_setopt(curl, CURLOPT_HTTPHEADER, headers);
    curl_easy_setopt(curl, CURLOPT_POSTFIELDS, body_str.c_str());
    curl_easy_setopt(curl, CURLOPT_POSTFIELDSIZE, static_cast<long>(body_str.size()));
    curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, write_cb);
    curl_easy_setopt(curl, CURLOPT_WRITEDATA, &response);
    curl_easy_setopt(curl, CURLOPT_TIMEOUT, 20L);

    CURLcode res = curl_easy_perform(curl);
    long http_code = 0;
    curl_easy_getinfo(curl, CURLINFO_RESPONSE_CODE, &http_code);

    curl_slist_free_all(headers);
    curl_easy_cleanup(curl);

    if (res != CURLE_OK) {
        out_error = curl_easy_strerror(res);
        return false;
    }
    if (http_code < 200 || http_code >= 300) {
        out_error = "Together Chat HTTP " + std::to_string(http_code) + ": " + response;
        return false;
    }

    try {
        auto j = nlohmann::json::parse(response);
        std::string raw = j.at("choices").at(0).at("message").at("content").get<std::string>();
        out_spoken_text = strip_and_extract_commands(raw, out_commands);
        return !out_spoken_text.empty() || !out_commands.empty();
    } catch (const std::exception& ex) {
        out_error = std::string("Chat JSON parse error: ") + ex.what();
        return false;
    }
}

}  // namespace ninja_robot
