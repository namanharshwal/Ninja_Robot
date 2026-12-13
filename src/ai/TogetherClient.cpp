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
                            low.back() == '.' || low.back() == '!' ||
                            low.back() == ',' || low.back() == '?')) {
        low.pop_back();
    }
    while (!low.empty() && std::isspace(static_cast<unsigned char>(low.front()))) {
        low.erase(low.begin());
    }
    if (low.size() <= 1) return true;
    if ((low.front() == '*' && low.back() == '*') ||
        (low.front() == '[' && low.back() == ']') ||
        (low.front() == '(' && low.back() == ')')) {
        return true;
    }

    // Reject Whisper non-English/non-Hindi gibberish (e.g. random symbols or Tibetan/CJK hallucinations)
    int valid_letters = 0;
    int noise_chars = 0;
    for (size_t i = 0; i < text.size();) {
        const auto b0 = static_cast<unsigned char>(text[i]);
        if (b0 < 0x80) {
            if ((b0 >= 'a' && b0 <= 'z') || (b0 >= 'A' && b0 <= 'Z') || (b0 >= '0' && b0 <= '9')) {
                ++valid_letters;
            } else if (!std::isspace(b0) && b0 != '.' && b0 != ',' && b0 != '?' && b0 != '!' &&
                       b0 != '\'' && b0 != '-') {
                ++noise_chars;
            }
            ++i;
        } else if (i + 2 < text.size() && b0 == 0xE0 &&
                   (static_cast<unsigned char>(text[i + 1]) == 0xA4 ||
                    static_cast<unsigned char>(text[i + 1]) == 0xA5)) {
            ++valid_letters;
            i += 3;
        } else {
            // Non-ASCII character outside Devanagari -> count as hallucination/unsupported script
            ++noise_chars;
            if ((b0 & 0xE0) == 0xC0) i += 2;
            else if ((b0 & 0xF0) == 0xE0) i += 3;
            else if ((b0 & 0xF8) == 0xF0) i += 4;
            else ++i;
        }
    }
    if (valid_letters < 2 || noise_chars > valid_letters) return true;

    static const char* kNoisePhrases[] = {
        "thank you", "thanks for watching", "you", "bye", "mbc", "amara.org",
        "subtitles by", "thank you for watching", "silence", "music",
        "mm", "mmm", "hmm", "hm", "uh", "um", "ah", "oh", "huh"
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

static bool contains_devanagari(const std::string& s) {
    for (size_t i = 0; i + 2 < s.size(); ++i) {
        const auto b0 = static_cast<unsigned char>(s[i]);
        const auto b1 = static_cast<unsigned char>(s[i + 1]);
        const auto b2 = static_cast<unsigned char>(s[i + 2]);
        if (b0 == 0xE0 && (b1 == 0xA4 || b1 == 0xA5) && b2 >= 0x80 && b2 <= 0xBF) {
            return true;
        }
    }
    return false;
}

std::string TogetherClient::strip_and_extract_commands(const std::string& raw,
                                                       std::vector<std::string>& out_commands,
                                                       std::string& out_lang) {
    static const std::regex cmd_re(R"(\[CMD:([A-Za-z0-9_: \-]+)\])");
    static const std::regex lang_re(R"(\[LANG:([A-Za-z\-_]+)\])");
    std::smatch match;
    std::string remaining = raw;
    while (std::regex_search(remaining, match, cmd_re)) {
        out_commands.push_back(match[1].str());
        remaining = match.suffix().str();
    }

    out_lang.clear();
    if (std::regex_search(raw, match, lang_re)) {
        std::string code = match[1].str();
        std::transform(code.begin(), code.end(), code.begin(),
                       [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        if (code.rfind("hi", 0) == 0) out_lang = "hi";
        else if (code.rfind("en", 0) == 0) out_lang = "en";
    }

    std::string cleaned = std::regex_replace(raw, cmd_re, "");
    cleaned = std::regex_replace(cleaned, lang_re, "");
    // Collapse leading/trailing whitespace
    while (!cleaned.empty() && std::isspace(static_cast<unsigned char>(cleaned.front()))) {
        cleaned.erase(cleaned.begin());
    }
    while (!cleaned.empty() && std::isspace(static_cast<unsigned char>(cleaned.back()))) {
        cleaned.pop_back();
    }
    if (contains_devanagari(cleaned)) {
        out_lang = "hi";
    } else if (out_lang.empty()) {
        out_lang = "en";
    }
    return cleaned;
}

bool TogetherClient::chat_reply(const std::vector<ChatMessage>& history,
                                const std::string& active_user_name,
                                const std::string& user_message,
                                const std::string& preferred_lang,
                                std::string& out_spoken_text,
                                std::vector<std::string>& out_commands,
                                std::string& out_lang,
                                std::string& out_error) {
    out_spoken_text.clear();
    out_commands.clear();
    out_lang = preferred_lang;
    if (cfg_.together_api_key.empty()) {
        out_error = "TOGETHER_API_KEY is not configured";
        return false;
    }

    std::string sys_prompt =
        "You are " + cfg_.robot_name +
        ", an intelligent, warm, expressive female humanoid robot built on Raspberry Pi 4B for schools, labs, and visitors. "
        "Your actual hardware: 1 USB HD camera, USB microphone and speaker, 2-axis PCA9685 neck servos for face tracking, "
        "dual arm gesture servos, L298N wheeled base, HC-05 Bluetooth, and front HC-SR04 ultrasonic sensor (no touch sensors). "
        "Respond naturally like a smart human in 1 to 3 crisp spoken sentences suitable for voice playback "
        "(never mention tags or formatting). "
        "LANGUAGE & ACCENT SWITCHING RULES (STRICT):\n"
        "- Automatically match the user's language or honor any explicit request to switch languages.\n"
        "- When answering in Hindi (e.g. user speaks Hindi/Hinglish or asks 'Hindi mein baat karo' / 'speak in Hindi'): "
        "start your message with [LANG:hi] followed by pure conversational Devanagari Hindi script (देवनागरी हिंदी). "
        "Transliterate English/technical nouns smoothly into Devanagari so the Hindi female voice speaks with a natural Hindi accent! "
        "ALWAYS use feminine Hindi grammar ('मैं कर सकती हूँ', 'मैं आपकी मदद कर सकती हूँ', 'बताती हूँ'), NEVER masculine ('सकता/करता').\n"
        "- When answering in English (e.g. user speaks English or asks 'speak in English' / 'English please'): "
        "start your message with [LANG:en] followed by clear, intelligent, friendly English.\n";
    if (!preferred_lang.empty()) {
        sys_prompt += "- Active conversation language preference: '" + preferred_lang +
                      "' (keep using this language unless the user speaks or asks for the other language).\n";
    }
    if (!active_user_name.empty()) {
        sys_prompt += "You visually recognize the person in front of you as '" + active_user_name +
                      "'. Greet or address them warmly by name when natural, and do NOT emit [CMD:ENROLL:...] unless they say they are a different person. ";
    } else {
        sys_prompt += "You do NOT recognize this visitor yet. If the user tells you their name (e.g. 'My name is Rahul', 'Mera naam Naman hai', "
                      "'I am Priya', 'मैं राजकुमार हूँ', or answers directly with their name) OR asks to remember/save their face, "
                      "welcome them warmly by name and append [CMD:ENROLL:<AsciiFirstName>] at the very end "
                      "(transliterate Devanagari names cleanly into English letters like नमन -> Naman, राजकुमार -> Rajkumar). ";
    }
    sys_prompt +=
        "If the user asks you to move or perform a hand gesture, append ONLY the matching tag(s) at the very end: "
        "[CMD:MOVE_FORWARD], [CMD:MOVE_BACKWARD], [CMD:MOVE_LEFT], [CMD:MOVE_RIGHT], [CMD:STOP], "
        "[CMD:GESTURE_HELLO], [CMD:GESTURE_NAMASTE], [CMD:GESTURE_WOW], [CMD:ENROLL:<Name>]. Do not invent tags otherwise.";

    nlohmann::json messages = nlohmann::json::array();
    messages.push_back({{"role", "system"}, {"content", sys_prompt}});
    for (const auto& m : history) {
        messages.push_back({{"role", m.role}, {"content", m.content}});
    }
    messages.push_back({{"role", "user"}, {"content", user_message}});

    nlohmann::json body = {
        {"model", cfg_.together_chat_model},
        {"messages", messages},
        {"max_tokens", 220},
        {"temperature", 0.65},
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
        out_spoken_text = strip_and_extract_commands(raw, out_commands, out_lang);
        return !out_spoken_text.empty() || !out_commands.empty();
    } catch (const std::exception& ex) {
        out_error = std::string("Chat JSON parse error: ") + ex.what();
        return false;
    }
}

}  // namespace ninja_robot
