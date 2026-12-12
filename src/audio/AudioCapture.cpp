#include "ninja_robot/audio/AudioCapture.hpp"

#include <alsa/asoundlib.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <deque>
#include <fstream>
#include <iostream>

namespace ninja_robot {

AudioCapture::AudioCapture(const RobotConfig& cfg) : cfg_(cfg) {}

AudioCapture::~AudioCapture() {
    stop();
}

std::string AudioCapture::detect_capture_device() const {
    if (!cfg_.audio_capture_device.empty() && cfg_.audio_capture_device != "auto") {
        return cfg_.audio_capture_device;
    }

    // Scan ALSA cards via /proc/asound/cards to prefer EMEET / USB mic
    std::ifstream in("/proc/asound/cards");
    std::string line;
    std::string fallback_usb;
    while (std::getline(in, line)) {
        if (line.empty() || !std::isdigit(static_cast<unsigned char>(line[1]))) continue;
        // Format: " 3 [C950           ]: USB-Audio - EMEET SmartCam C950"
        auto lb = line.find('[');
        auto rb = line.find(']');
        if (lb == std::string::npos || rb == std::string::npos) continue;
        int card_idx = std::stoi(line.substr(0, lb));
        std::string lower = line;
        std::transform(lower.begin(), lower.end(), lower.begin(),
                       [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        if (lower.find("emeet") != std::string::npos || lower.find("smartcam") != std::string::npos) {
            return "plughw:" + std::to_string(card_idx) + ",0";
        }
        if (lower.find("usb") != std::string::npos && fallback_usb.empty()) {
            fallback_usb = "plughw:" + std::to_string(card_idx) + ",0";
        }
    }
    return fallback_usb;
}

bool AudioCapture::start() {
    if (running_.load()) return true;
    resolved_device_ = detect_capture_device();
    running_.store(true);
    worker_ = std::thread(&AudioCapture::capture_loop, this);
    return true;
}

void AudioCapture::stop() {
    running_.store(false);
    if (worker_.joinable()) {
        worker_.join();
    }
}

void AudioCapture::set_muted(bool muted) {
    muted_.store(muted);
}

std::vector<uint8_t> AudioCapture::encode_wav(const std::vector<int16_t>& samples, int sample_rate) {
    const uint32_t data_bytes = static_cast<uint32_t>(samples.size() * sizeof(int16_t));
    const uint32_t riff_size = 36 + data_bytes;
    const uint16_t channels = 1;
    const uint16_t bits_per_sample = 16;
    const uint32_t byte_rate = static_cast<uint32_t>(sample_rate) * channels * bits_per_sample / 8;
    const uint16_t block_align = channels * bits_per_sample / 8;

    std::vector<uint8_t> wav;
    wav.reserve(44 + data_bytes);
    auto push_str = [&](const char* s) { wav.insert(wav.end(), s, s + 4); };
    auto push_u32 = [&](uint32_t v) {
        wav.push_back(static_cast<uint8_t>(v & 0xFF));
        wav.push_back(static_cast<uint8_t>((v >> 8) & 0xFF));
        wav.push_back(static_cast<uint8_t>((v >> 16) & 0xFF));
        wav.push_back(static_cast<uint8_t>((v >> 24) & 0xFF));
    };
    auto push_u16 = [&](uint16_t v) {
        wav.push_back(static_cast<uint8_t>(v & 0xFF));
        wav.push_back(static_cast<uint8_t>((v >> 8) & 0xFF));
    };

    push_str("RIFF");
    push_u32(riff_size);
    push_str("WAVE");
    push_str("fmt ");
    push_u32(16);
    push_u16(1);  // PCM
    push_u16(channels);
    push_u32(static_cast<uint32_t>(sample_rate));
    push_u32(byte_rate);
    push_u16(block_align);
    push_u16(bits_per_sample);
    push_str("data");
    push_u32(data_bytes);

    const uint8_t* raw = reinterpret_cast<const uint8_t*>(samples.data());
    wav.insert(wav.end(), raw, raw + data_bytes);
    return wav;
}

void AudioCapture::capture_loop() {
    const int rate = cfg_.sample_rate;
    const snd_pcm_uframes_t chunk_frames = static_cast<snd_pcm_uframes_t>(rate / 50);  // 20ms = 320 samples
    const size_t preroll_chunks = 20;  // 400ms pre-roll
    const int silence_limit_chunks = std::max(5, cfg_.vad_silence_ms / 20);
    const int max_chunks = std::max(50, cfg_.max_utterance_ms / 20);

    snd_pcm_t* pcm = nullptr;
    bool logged_missing_mic = false;
    auto open_pcm = [&]() -> bool {
        resolved_device_ = detect_capture_device();
        if (resolved_device_.empty()) {
            if (!logged_missing_mic) {
                std::cerr << "[AudioCapture] Waiting for USB microphone...\n";
                logged_missing_mic = true;
            }
            return false;
        }
        if (snd_pcm_open(&pcm, resolved_device_.c_str(), SND_PCM_STREAM_CAPTURE, 0) < 0) {
            return false;
        }
        if (snd_pcm_set_params(pcm, SND_PCM_FORMAT_S16_LE, SND_PCM_ACCESS_RW_INTERLEAVED,
                               1, static_cast<unsigned int>(rate), 1, 100000) < 0) {
            snd_pcm_close(pcm);
            pcm = nullptr;
            return false;
        }
        logged_missing_mic = false;
        std::cout << "[AudioCapture] ALSA mic active on " << resolved_device_
                  << " (" << rate << " Hz mono)\n";
        return true;
    };

    std::vector<int16_t> chunk(chunk_frames);
    std::deque<std::vector<int16_t>> preroll;
    std::vector<int16_t> utterance;
    bool in_speech = false;
    int silent_chunks = 0;
    int speech_chunks = 0;

    while (running_.load()) {
        if (!pcm) {
            if (!open_pcm()) {
                std::this_thread::sleep_for(std::chrono::milliseconds(1000));
                continue;
            }
        }

        snd_pcm_sframes_t rc = snd_pcm_readi(pcm, chunk.data(), chunk_frames);
        if (rc < 0) {
            rc = snd_pcm_recover(pcm, static_cast<int>(rc), 1);
            if (rc < 0) {
                snd_pcm_close(pcm);
                pcm = nullptr;
                std::this_thread::sleep_for(std::chrono::milliseconds(500));
                continue;
            }
            continue;
        }
        if (rc == 0) continue;

        if (muted_.load()) {
            in_speech = false;
            speech_active_.store(false);
            current_rms_.store(0.0);
            utterance.clear();
            preroll.clear();
            continue;
        }

        double sum_sq = 0.0;
        for (snd_pcm_sframes_t i = 0; i < rc; ++i) {
            const double v = static_cast<double>(chunk[static_cast<size_t>(i)]) / 32768.0;
            sum_sq += v * v;
        }
        const double rms = std::sqrt(sum_sq / static_cast<double>(rc));
        current_rms_.store(rms);

        const bool is_loud = rms >= cfg_.vad_rms_threshold;

        if (!in_speech) {
            preroll.emplace_back(chunk.begin(), chunk.begin() + rc);
            if (preroll.size() > preroll_chunks) preroll.pop_front();

            if (is_loud) {
                in_speech = true;
                speech_active_.store(true);
                silent_chunks = 0;
                speech_chunks = 0;
                utterance.clear();
                for (const auto& p : preroll) {
                    utterance.insert(utterance.end(), p.begin(), p.end());
                }
                preroll.clear();
            }
        } else {
            utterance.insert(utterance.end(), chunk.begin(), chunk.begin() + rc);
            ++speech_chunks;
            if (is_loud) {
                silent_chunks = 0;
            } else {
                ++silent_chunks;
            }

            if (silent_chunks >= silence_limit_chunks || speech_chunks >= max_chunks) {
                in_speech = false;
                speech_active_.store(false);

                // Ignore ultra-short accidental clicks (< 350ms active)
                if (speech_chunks >= 18 && on_utterance_) {
                    auto wav = encode_wav(utterance, rate);
                    on_utterance_(std::move(wav));
                }
                utterance.clear();
                silent_chunks = 0;
                speech_chunks = 0;
            }
        }
    }

    if (pcm) {
        snd_pcm_close(pcm);
    }
}

}  // namespace ninja_robot
