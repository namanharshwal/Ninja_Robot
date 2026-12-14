#include "ninja_robot/ai/TogetherClient.hpp"

#include <algorithm>
#include <arpa/inet.h>
#include <atomic>
#include <cctype>
#include <chrono>
#include <curl/curl.h>
#include <iostream>
#include <mutex>
#include <netdb.h>
#include <nlohmann/json.hpp>
#include <regex>
#include <thread>

namespace ninja_robot {
namespace {

size_t write_cb(void* contents, size_t size, size_t nmemb, void* userp) {
    auto* str = static_cast<std::string*>(userp);
    str->append(static_cast<const char*>(contents), size * nmemb);
    return size * nmemb;
}

std::mutex g_dns_cache_mu;
std::vector<std::string> g_together_ips;
std::chrono::steady_clock::time_point g_together_dns_at;

void rank_together_ips_parallel(std::vector<std::string>& ips) {
    if (ips.size() <= 1) return;
    struct Probe {
        std::string ip;
        long long ms = 999999;
    };
    std::vector<Probe> probes(ips.size());
    std::vector<std::thread> workers;
    workers.reserve(ips.size());
    for (size_t i = 0; i < ips.size(); ++i) {
        probes[i].ip = ips[i];
        workers.emplace_back([&, i]() {
            CURL* c = curl_easy_init();
            if (!c) return;
            const std::string entry = "api.together.xyz:443:" + probes[i].ip;
            curl_slist* rlist = curl_slist_append(nullptr, entry.c_str());
            std::string discard;
            curl_easy_setopt(c, CURLOPT_URL, "https://api.together.xyz/v1/models");
            curl_easy_setopt(c, CURLOPT_NOBODY, 1L);
            curl_easy_setopt(c, CURLOPT_HTTP_VERSION, CURL_HTTP_VERSION_1_1);
            curl_easy_setopt(c, CURLOPT_IPRESOLVE, CURL_IPRESOLVE_V4);
            curl_easy_setopt(c, CURLOPT_NOSIGNAL, 1L);
            curl_easy_setopt(c, CURLOPT_CONNECTTIMEOUT_MS, 2500L);
            curl_easy_setopt(c, CURLOPT_TIMEOUT_MS, 2800L);
            curl_easy_setopt(c, CURLOPT_RESOLVE, rlist);
            curl_easy_setopt(c, CURLOPT_WRITEFUNCTION, write_cb);
            curl_easy_setopt(c, CURLOPT_WRITEDATA, &discard);
            const auto t0 = std::chrono::steady_clock::now();
            if (curl_easy_perform(c) == CURLE_OK) {
                probes[i].ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                    std::chrono::steady_clock::now() - t0).count();
            }
            curl_slist_free_all(rlist);
            curl_easy_cleanup(c);
        });
    }
    for (auto& w : workers) w.join();
    std::sort(probes.begin(), probes.end(),
              [](const Probe& a, const Probe& b) { return a.ms < b.ms; });
    ips.clear();
    for (const auto& p : probes) {
        ips.push_back(p.ip);
    }
    if (!probes.empty() && probes[0].ms < 999999) {
        std::cout << "[TogetherAI] Ranked fastest endpoint: " << probes[0].ip
                  << " (" << probes[0].ms << " ms)\n";
    }
}

std::vector<std::string> get_cached_together_ipv4s(bool force_refresh = false) {
    {
        std::lock_guard<std::mutex> lk(g_dns_cache_mu);
        const auto now = std::chrono::steady_clock::now();
        if (!force_refresh && !g_together_ips.empty() &&
            std::chrono::duration_cast<std::chrono::seconds>(now - g_together_dns_at).count() < 1800) {
            return g_together_ips;
        }
    }
    addrinfo hints{};
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_STREAM;
    addrinfo* res = nullptr;
    std::vector<std::string> resolved;
    if (getaddrinfo("api.together.xyz", "443", &hints, &res) == 0 && res) {
        for (auto* p = res; p; p = p->ai_next) {
            char buf[INET_ADDRSTRLEN]{};
            auto* addr = reinterpret_cast<sockaddr_in*>(p->ai_addr);
            if (inet_ntop(AF_INET, &addr->sin_addr, buf, sizeof(buf))) {
                if (std::find(resolved.begin(), resolved.end(), std::string(buf)) == resolved.end()) {
                    resolved.emplace_back(buf);
                }
            }
        }
        freeaddrinfo(res);
    }
    if (resolved.empty()) {
        resolved = {"104.18.43.158", "172.64.144.98"};
    }
    rank_together_ips_parallel(resolved);

    std::lock_guard<std::mutex> lk(g_dns_cache_mu);
    g_together_ips = std::move(resolved);
    g_together_dns_at = std::chrono::steady_clock::now();
    return g_together_ips;
}

curl_slist* apply_cached_dns(CURL* curl, size_t attempt_offset = 0) {
    const auto ips = get_cached_together_ipv4s(false);
    if (ips.empty()) return nullptr;
    const size_t idx = attempt_offset % ips.size();
    const std::string entry = "api.together.xyz:443:" + ips[idx];
    curl_slist* resolve_list = curl_slist_append(nullptr, entry.c_str());
    if (resolve_list) {
        curl_easy_setopt(curl, CURLOPT_RESOLVE, resolve_list);
    }
    return resolve_list;
}

void rotate_together_ip() {
    std::lock_guard<std::mutex> lk(g_dns_cache_mu);
    if (g_together_ips.size() > 1) {
        std::rotate(g_together_ips.begin(), g_together_ips.begin() + 1, g_together_ips.end());
    }
}

bool is_whisper_hallucination(const std::string& text, size_t wav_bytes_len) {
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

    // Reject Whisper non-English/non-Hindi hallucinations (Latvian, CJK, Cyrillic, Arabic, etc.)
    // Allow standard ASCII letters, digits, math/currency punctuation, and Devanagari script.
    int valid_letters = 0;
    int foreign_script = 0;
    for (size_t i = 0; i < text.size();) {
        const auto b0 = static_cast<unsigned char>(text[i]);
        if (b0 < 0x80) {
            if ((b0 >= 'a' && b0 <= 'z') || (b0 >= 'A' && b0 <= 'Z') || (b0 >= '0' && b0 <= '9')) {
                ++valid_letters;
            }
            ++i;
        } else if (i + 2 < text.size() && b0 == 0xE0 &&
                   (static_cast<unsigned char>(text[i + 1]) == 0xA4 ||
                    static_cast<unsigned char>(text[i + 1]) == 0xA5)) {
            ++valid_letters;
            i += 3;
        } else if (i + 2 < text.size() && b0 == 0xE2 &&
                   (static_cast<unsigned char>(text[i + 1]) == 0x80 ||
                    static_cast<unsigned char>(text[i + 1]) == 0x82)) {
            // Allow common UTF-8 punctuation / ₹ currency symbol
            i += 3;
        } else if (i + 1 < text.size() && b0 == 0xC2 &&
                   static_cast<unsigned char>(text[i + 1]) == 0xB0) {
            // Allow degree symbol (°)
            i += 2;
        } else {
            ++foreign_script;
            if ((b0 & 0xE0) == 0xC0) i += 2;
            else if ((b0 & 0xF0) == 0xE0) i += 3;
            else if ((b0 & 0xF8) == 0xF0) i += 4;
            else ++i;
        }
    }
    if (valid_letters < 2 || foreign_script > std::max(2, valid_letters / 4)) return true;

    const size_t wav_ms = (wav_bytes_len > 44) ? (((wav_bytes_len - 44) * 1000) / 32000) : 0;
    if (wav_ms < 900 && (low == "thank you" || low == "thanks" || low == "bye" || low == "okay")) {
        return true;
    }

    static const char* kNoisePhrases[] = {
        "thanks for watching", "you", "mbc", "amara.org",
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
    stt_curl_ = curl_easy_init();
    chat_curl_ = curl_easy_init();
}

TogetherClient::~TogetherClient() {
    {
        std::lock_guard<std::mutex> lk(stt_mu_);
        if (stt_curl_) {
            curl_easy_cleanup(static_cast<CURL*>(stt_curl_));
            stt_curl_ = nullptr;
        }
    }
    {
        std::lock_guard<std::mutex> lk(chat_mu_);
        if (chat_curl_) {
            curl_easy_cleanup(static_cast<CURL*>(chat_curl_));
            chat_curl_ = nullptr;
        }
    }
}

void TogetherClient::configure_persistent_curl(void* curl_handle, long timeout_sec) {
    CURL* c = static_cast<CURL*>(curl_handle);
    curl_easy_reset(c);
    curl_easy_setopt(c, CURLOPT_USERAGENT, "NinjaRobot/1.0");
    curl_easy_setopt(c, CURLOPT_HTTP_VERSION, CURL_HTTP_VERSION_1_1);
    curl_easy_setopt(c, CURLOPT_IPRESOLVE, CURL_IPRESOLVE_V4);
    curl_easy_setopt(c, CURLOPT_NOSIGNAL, 1L);
    curl_easy_setopt(c, CURLOPT_CONNECTTIMEOUT, 7L);
    curl_easy_setopt(c, CURLOPT_TCP_KEEPALIVE, 1L);
    curl_easy_setopt(c, CURLOPT_TCP_KEEPIDLE, 10L);
    curl_easy_setopt(c, CURLOPT_TCP_KEEPINTVL, 5L);
    curl_easy_setopt(c, CURLOPT_TCP_NODELAY, 1L);
    curl_easy_setopt(c, CURLOPT_DNS_CACHE_TIMEOUT, 1800L);
    curl_easy_setopt(c, CURLOPT_FORBID_REUSE, 0L);
    curl_easy_setopt(c, CURLOPT_FRESH_CONNECT, 0L);
    curl_easy_setopt(c, CURLOPT_TIMEOUT, timeout_sec);
}

void TogetherClient::warmup() {
    if (cfg_.together_api_key.empty()) return;
    (void)get_cached_together_ipv4s(true);
    auto warm_handle = [&](void* h, std::mutex& mu) {
        std::lock_guard<std::mutex> lk(mu);
        if (!h) return;
        CURL* c = static_cast<CURL*>(h);
        configure_persistent_curl(c, 6L);
        curl_slist* resolve_list = apply_cached_dns(c, 0);
        std::string discard;
        curl_slist* headers = nullptr;
        const std::string auth = "Authorization: Bearer " + cfg_.together_api_key;
        headers = curl_slist_append(headers, auth.c_str());
        curl_easy_setopt(c, CURLOPT_URL, "https://api.together.xyz/v1/models");
        curl_easy_setopt(c, CURLOPT_NOBODY, 1L);
        curl_easy_setopt(c, CURLOPT_HTTPHEADER, headers);
        curl_easy_setopt(c, CURLOPT_WRITEFUNCTION, write_cb);
        curl_easy_setopt(c, CURLOPT_WRITEDATA, &discard);
        curl_easy_perform(c);
        curl_slist_free_all(headers);
        if (resolve_list) curl_slist_free_all(resolve_list);
    };
    warm_handle(chat_curl_, chat_mu_);
    warm_handle(stt_curl_, stt_mu_);
    std::cout << "[TogetherAI] HTTP/1.1 keep-alive STT+Chat warmed (" << cfg_.together_chat_model << ")\n";
}

void TogetherClient::keepalive_if_idle() {
    if (cfg_.together_api_key.empty()) return;
    auto ping_if_free = [&](void* h, std::mutex& mu) {
        std::unique_lock<std::mutex> lk(mu, std::try_to_lock);
        if (!lk.owns_lock() || !h) return;
        CURL* c = static_cast<CURL*>(h);
        configure_persistent_curl(c, 4L);
        curl_slist* resolve_list = apply_cached_dns(c, 0);
        std::string discard;
        curl_slist* headers = nullptr;
        const std::string auth = "Authorization: Bearer " + cfg_.together_api_key;
        headers = curl_slist_append(headers, auth.c_str());
        curl_easy_setopt(c, CURLOPT_URL, "https://api.together.xyz/v1/models");
        curl_easy_setopt(c, CURLOPT_NOBODY, 1L);
        curl_easy_setopt(c, CURLOPT_HTTPHEADER, headers);
        curl_easy_setopt(c, CURLOPT_WRITEFUNCTION, write_cb);
        curl_easy_setopt(c, CURLOPT_WRITEDATA, &discard);
        if (curl_easy_perform(c) != CURLE_OK) {
            rotate_together_ip();
        }
        curl_slist_free_all(headers);
        if (resolve_list) curl_slist_free_all(resolve_list);
    };
    ping_if_free(chat_curl_, chat_mu_);
    ping_if_free(stt_curl_, stt_mu_);
}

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

    std::lock_guard<std::mutex> lk(stt_mu_);
    CURLcode res = CURLE_OK;
    long http_code = 0;
    std::string response;

    for (int attempt = 0; attempt < 2; ++attempt) {
        if (!stt_curl_) stt_curl_ = curl_easy_init();
        CURL* curl = static_cast<CURL*>(stt_curl_);
        if (!curl) {
            out_error = "curl_easy_init failed";
            return false;
        }
        configure_persistent_curl(curl, 18L);
        curl_slist* resolve_list = apply_cached_dns(curl, static_cast<size_t>(attempt));

        response.clear();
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
        curl_easy_setopt(curl, CURLOPT_HTTPHEADER, headers);
        curl_easy_setopt(curl, CURLOPT_MIMEPOST, mime);
        curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, write_cb);
        curl_easy_setopt(curl, CURLOPT_WRITEDATA, &response);

        res = curl_easy_perform(curl);
        http_code = 0;
        curl_easy_getinfo(curl, CURLINFO_RESPONSE_CODE, &http_code);

        curl_mime_free(mime);
        curl_slist_free_all(headers);
        if (resolve_list) curl_slist_free_all(resolve_list);

        if (res == CURLE_OK && http_code >= 200 && http_code < 300) {
            break;
        }
        const bool transient = (res != CURLE_OK) || http_code >= 500 || http_code == 429 || http_code == 0;
        if (attempt == 0 && transient) {
            rotate_together_ip();
            curl_easy_cleanup(curl);
            stt_curl_ = curl_easy_init();
            std::this_thread::sleep_for(std::chrono::milliseconds(80));
            continue;
        }
        break;
    }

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
        if (is_whisper_hallucination(out_text, wav_bytes.size())) {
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

bool TogetherClient::chat_reply_streaming(
    const std::vector<ChatMessage>& history,
    const std::string& active_user_name,
    const std::string& user_memory_facts,
    const std::string& situation_context,
    const std::string& user_message,
    const std::string& preferred_lang,
    std::function<void(const std::string& sentence, const std::string& lang)> on_sentence,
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
        ", a lively, warm, witty female AI personal assistant inside a Raspberry Pi 4B humanoid robot (face camera, neck servos, arms, ZK-5AD wheels, HC-SR04).\n"
        "STYLE (HUMAN-LIKE & FAST):\n"
        "- Sound like a warm real friend (not a textbook). React naturally ('अरे वाह!', 'Good question!'), match length (1-2 crisp sentences for quick chat/commands; 3-6 natural sentences for detailed explanations).\n"
        "- Open immediately with a complete Sentence 1 ending in '.' or '।' for instant streaming voice; plain spoken words ONLY (no bullets, markdown, or emojis).\n"
        "- Hindi/Hinglish (e.g. 'kaise ho', Devanagari): start with [LANG:hi] and speak STRICTLY pure Devanagari Hindi (देवनागरी, feminine verbs 'बताती हूँ'/'कर सकती हूँ').\n"
        "- English: start with [LANG:en] and speak natural Indian English.\n";
    if (!situation_context.empty()) {
        sys_prompt += "- Live robot telemetry & situation: " + situation_context + "\n";
    }
    if (!preferred_lang.empty()) {
        sys_prompt += "- Active language preference: '" + preferred_lang + "' unless user switches.\n";
    }
    if (!active_user_name.empty()) {
        sys_prompt += "- Person currently in front of you (recognized by face): '" + active_user_name + "'. Address them warmly when natural and maintain conversation continuity. ";
        if (!user_memory_facts.empty()) {
            sys_prompt += "Saved profile & context for " + active_user_name + ": " + user_memory_facts + ". ";
        }
        sys_prompt += "If they share a useful personal fact (interest, role, favorite topic, class), append [CMD:REMEMBER:<short fact>] at the end (ASCII or concise). ";
    } else {
        sys_prompt += "- Unrecognized visitor: if they mention their name (e.g. 'My name is Naman', 'Mera naam Rahul hai', 'I am Priya'), greet them warmly by name and append [CMD:ENROLL:<AsciiFirstName>] at the very end. ";
    }
    sys_prompt +=
        "ROBOT TASK COMMANDS (append ONLY when user asks you to perform a physical/system action, NEVER mid-sentence): "
        "[CMD:MOVE_FORWARD], [CMD:MOVE_BACKWARD], [CMD:MOVE_LEFT], [CMD:MOVE_RIGHT], [CMD:STOP], "
        "[CMD:START_PATROL], [CMD:STOP_PATROL], [CMD:AUTONOMOUS_ON], [CMD:MANUAL_MODE], "
        "[CMD:AUTO_TRACK_ON], [CMD:AUTO_TRACK_OFF], [CMD:LOOK_LEFT], [CMD:LOOK_RIGHT], [CMD:LOOK_UP], [CMD:LOOK_DOWN], [CMD:CENTER_NECK], [CMD:TEST_NECK], "
        "[CMD:GESTURE_HELLO], [CMD:GESTURE_NAMASTE], [CMD:GESTURE_WOW], [CMD:GESTURE_NEUTRAL], [CMD:SLEEP_MODE].";

    nlohmann::json messages = nlohmann::json::array();
    messages.push_back({{"role", "system"}, {"content", sys_prompt}});
    for (const auto& m : history) {
        messages.push_back({{"role", m.role}, {"content", m.content}});
    }
    messages.push_back({{"role", "user"}, {"content", user_message}});

    nlohmann::json body = {
        {"model", cfg_.together_chat_model},
        {"messages", messages},
        {"max_tokens", 520},
        {"temperature", 0.65},
        {"stream", true},
        {"chat_template_kwargs", {{"enable_thinking", false}}}
    };
    const std::string body_str = body.dump();

    struct StreamCtx {
        std::string sse_buf;
        std::string raw_err;
        std::string full_raw;
        std::string pending;
        std::string detected_lang;
        std::function<void(const std::string&, const std::string&)> on_sentence;

        void flush_ready_sentences() {
            // Wait if an opening bracket tag hasn't closed yet
            while (true) {
                auto lb = pending.find('[');
                if (lb != std::string::npos) {
                    auto rb = pending.find(']', lb);
                    if (rb == std::string::npos) return;  // Tag mid-stream, wait for ']'
                    const std::string tag = pending.substr(lb, rb - lb + 1);
                    if (tag.rfind("[LANG:hi", 0) == 0 || tag.rfind("[lang:hi", 0) == 0) detected_lang = "hi";
                    else if (tag.rfind("[LANG:en", 0) == 0 || tag.rfind("[lang:en", 0) == 0) detected_lang = "en";
                    pending.erase(lb, rb - lb + 1);
                    continue;
                }
                break;
            }
            while (!pending.empty() && std::isspace(static_cast<unsigned char>(pending.front()))) {
                pending.erase(pending.begin());
            }
            if (!on_sentence || pending.size() < 64) return;

            // Find clean sentence boundary once enough phrase text exists so tiny acknowledgements stay batched
            size_t split_end = std::string::npos;
            for (size_t i = 0; i < pending.size(); ++i) {
                const auto b0 = static_cast<unsigned char>(pending[i]);
                if ((b0 == '.' || b0 == '!' || b0 == '?' || b0 == '\n') && i >= 60) {
                    if (b0 == '.' && i > 0 && std::isdigit(static_cast<unsigned char>(pending[i - 1])) &&
                        i + 1 < pending.size() && std::isdigit(static_cast<unsigned char>(pending[i + 1]))) {
                        continue;  // Decimal number like 3.14
                    }
                    split_end = i + 1;
                    break;
                }
                if ((b0 == ',' || b0 == ';') && i >= 180 &&
                    i + 1 < pending.size() && pending[i + 1] == ' ') {
                    split_end = i + 1;
                    break;
                }
                if (b0 == 0xE0 && i + 2 < pending.size() &&
                    static_cast<unsigned char>(pending[i + 1]) == 0xA5 &&
                    static_cast<unsigned char>(pending[i + 2]) == 0xA4 && i >= 60) {
                    split_end = i + 3;
                    break;
                }
            }
            if (split_end == std::string::npos) return;

            std::string sent = pending.substr(0, split_end);
            pending.erase(0, split_end);
            while (!sent.empty() && std::isspace(static_cast<unsigned char>(sent.back()))) sent.pop_back();
            if (!sent.empty()) {
                std::string slang = contains_devanagari(sent) ? "hi" : "en";
                on_sentence(sent, slang);
            }
        }
    } ctx;
    ctx.detected_lang = preferred_lang;
    ctx.on_sentence = std::move(on_sentence);

    auto sse_write_cb = [](void* ptr, size_t size, size_t nmemb, void* userp) -> size_t {
        auto* sc = static_cast<StreamCtx*>(userp);
        const size_t n = size * nmemb;
        sc->sse_buf.append(static_cast<const char*>(ptr), n);
        sc->raw_err.append(static_cast<const char*>(ptr), std::min<size_t>(n, 512));

        size_t pos = 0;
        while (true) {
            size_t nl = sc->sse_buf.find('\n', pos);
            if (nl == std::string::npos) {
                if (pos > 0) sc->sse_buf.erase(0, pos);
                break;
            }
            std::string line = sc->sse_buf.substr(pos, nl - pos);
            pos = nl + 1;
            while (!line.empty() && (line.back() == '\r' || line.back() == ' ')) line.pop_back();
            if (line.rfind("data:", 0) == 0) {
                std::string payload_str = line.substr(5);
                if (!payload_str.empty() && payload_str.front() == ' ') payload_str.erase(0, 1);
                if (payload_str == "[DONE]") continue;
                try {
                    auto j = nlohmann::json::parse(payload_str);
                    if (j.contains("choices") && !j["choices"].empty()) {
                        auto& ch0 = j["choices"][0];
                        if (ch0.contains("delta") && ch0["delta"].contains("content") &&
                            ch0["delta"]["content"].is_string()) {
                            const std::string tok = ch0["delta"]["content"].get<std::string>();
                            sc->full_raw += tok;
                            sc->pending += tok;
                            sc->flush_ready_sentences();
                        }
                    }
                } catch (...) {}
            }
        }
        return n;
    };

    std::lock_guard<std::mutex> lk(chat_mu_);
    CURLcode res = CURLE_OK;
    long http_code = 0;

    for (int attempt = 0; attempt < 2; ++attempt) {
        if (!chat_curl_) chat_curl_ = curl_easy_init();
        CURL* curl = static_cast<CURL*>(chat_curl_);
        if (!curl) {
            out_error = "curl_easy_init failed";
            return false;
        }
        configure_persistent_curl(curl, 18L);
        curl_slist* resolve_list = apply_cached_dns(curl, static_cast<size_t>(attempt));

        curl_slist* headers = nullptr;
        const std::string auth = "Authorization: Bearer " + cfg_.together_api_key;
        headers = curl_slist_append(headers, auth.c_str());
        headers = curl_slist_append(headers, "Content-Type: application/json");

        curl_easy_setopt(curl, CURLOPT_URL, "https://api.together.xyz/v1/chat/completions");
        curl_easy_setopt(curl, CURLOPT_HTTPHEADER, headers);
        curl_easy_setopt(curl, CURLOPT_POSTFIELDS, body_str.c_str());
        curl_easy_setopt(curl, CURLOPT_POSTFIELDSIZE, static_cast<long>(body_str.size()));
        curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, static_cast<size_t (*)(void*, size_t, size_t, void*)>(sse_write_cb));
        curl_easy_setopt(curl, CURLOPT_WRITEDATA, &ctx);

        res = curl_easy_perform(curl);
        http_code = 0;
        curl_easy_getinfo(curl, CURLINFO_RESPONSE_CODE, &http_code);
        curl_slist_free_all(headers);
        if (resolve_list) curl_slist_free_all(resolve_list);

        if (res == CURLE_OK && http_code >= 200 && http_code < 300) {
            break;
        }
        const bool transient = (res != CURLE_OK) || http_code >= 500 || http_code == 429 || http_code == 0;
        if (attempt == 0 && transient && ctx.full_raw.empty()) {
            rotate_together_ip();
            curl_easy_cleanup(curl);
            chat_curl_ = curl_easy_init();
            ctx.sse_buf.clear();
            ctx.raw_err.clear();
            ctx.pending.clear();
            std::this_thread::sleep_for(std::chrono::milliseconds(80));
            continue;
        }
        break;
    }

    if (res != CURLE_OK) {
        out_error = curl_easy_strerror(res);
        return false;
    }
    if (http_code < 200 || http_code >= 300) {
        out_error = "Together Chat HTTP " + std::to_string(http_code) + ": " + ctx.raw_err;
        return false;
    }

    out_spoken_text = strip_and_extract_commands(ctx.full_raw, out_commands, out_lang);
    if (ctx.on_sentence) {
        std::vector<std::string> dummy_cmds;
        std::string tail_lang = out_lang;
        std::string tail = strip_and_extract_commands(ctx.pending, dummy_cmds, tail_lang);
        if (!tail.empty()) {
            const std::string chosen = contains_devanagari(tail)
                                           ? "hi"
                                           : (!out_lang.empty() ? out_lang : tail_lang);
            ctx.on_sentence(tail, chosen);
        }
    }
    return !out_spoken_text.empty() || !out_commands.empty();
}

bool TogetherClient::chat_reply(const std::vector<ChatMessage>& history,
                                const std::string& active_user_name,
                                const std::string& user_message,
                                const std::string& preferred_lang,
                                std::string& out_spoken_text,
                                std::vector<std::string>& out_commands,
                                std::string& out_lang,
                                std::string& out_error) {
    return chat_reply_streaming(history, active_user_name, "", "", user_message, preferred_lang,
                                nullptr, out_spoken_text, out_commands, out_lang, out_error);
}

}  // namespace ninja_robot
