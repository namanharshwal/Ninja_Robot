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
    int32_t max_abs = 0;
    for (int16_t s : samples) {
        const int32_t v = std::abs(static_cast<int32_t>(s));
        if (v > max_abs) max_abs = v;
    }
    std::vector<int16_t> scaled;
    const std::vector<int16_t>* src = &samples;
    if (max_abs > 400 && max_abs < 12000) {
        const double gain = std::min(2.5, 14000.0 / static_cast<double>(max_abs));
        scaled.resize(samples.size());
        for (size_t i = 0; i < samples.size(); ++i) {
            scaled[i] = static_cast<int16_t>(
                std::clamp(std::lround(static_cast<double>(samples[i]) * gain), -32767L, 32767L));
        }
        src = &scaled;
    }

    const uint32_t data_bytes = static_cast<uint32_t>(src->size() * sizeof(int16_t));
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

    const uint8_t* raw = reinterpret_cast<const uint8_t*>(src->data());
    wav.insert(wav.end(), raw, raw + data_bytes);
    return wav;
}

void AudioCapture::capture_loop() {
    const int rate = cfg_.sample_rate;
    const snd_pcm_uframes_t chunk_frames = static_cast<snd_pcm_uframes_t>(rate / 50);  // 20ms = 320 samples
    const size_t preroll_chunks = 18;  // 360ms pre-roll preserves initial consonants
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
                  << " (" << rate << " Hz mono, DSP noise cancellation ON)\n";
        return true;
    };

    std::vector<int16_t> chunk(chunk_frames);
    std::vector<int16_t> clean_chunk(chunk_frames);
    std::deque<std::vector<int16_t>> preroll;
    std::vector<int16_t> utterance;
    bool in_speech = false;
    int onset_chunks = 0;
    int onset_miss = 0;
    int silent_chunks = 0;
    int speech_chunks = 0;
    int voiced_chunks = 0;
    double sum_voiced_rms = 0.0;
    double peak_rms = 0.0;

    // 2-stage real-time DSP noise cancellation (@ 16 kHz):
    // 1) High-pass @ ~180 Hz (kills servo hum, chassis vibration, DC rumble)
    // 2) Low-pass @ ~3800 Hz (attenuates fan hiss & aliasing above voice formants)
    // 3) Smooth noise-floor downward expander (suppresses ambient room hiss during speech gaps)
    const double fs = static_cast<double>(rate);
    constexpr double kPi = 3.14159265358979323846;
    const double hp_alpha = std::exp(-2.0 * kPi * 180.0 / fs);
    const double lp_alpha = 1.0 - std::exp(-2.0 * kPi * 3800.0 / fs);
    double hp_prev_x = 0.0;
    double hp_prev_y = 0.0;
    double lp_prev_y = 0.0;
    double noise_floor = 0.008;
    double expander_gain = 1.0;
    int calib_frames = 0;

    while (running_.load()) {
        if (!pcm) {
            if (!open_pcm()) {
                std::this_thread::sleep_for(std::chrono::milliseconds(800));
                continue;
            }
            hp_prev_x = 0.0;
            hp_prev_y = 0.0;
            lp_prev_y = 0.0;
            noise_floor = 0.008;
            expander_gain = 1.0;
            calib_frames = 0;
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

        double sum_sq = 0.0;
        for (snd_pcm_sframes_t i = 0; i < rc; ++i) {
            const double x = static_cast<double>(chunk[static_cast<size_t>(i)]) / 32768.0;
            const double hp = hp_alpha * (hp_prev_y + x - hp_prev_x);
            hp_prev_x = x;
            hp_prev_y = hp;
            const double bp = lp_prev_y + lp_alpha * (hp - lp_prev_y);
            lp_prev_y = bp;
            sum_sq += bp * bp;
            const long s_clamped = std::clamp(std::lround(bp * 32768.0), -32768L, 32767L);
            clean_chunk[static_cast<size_t>(i)] = static_cast<int16_t>(s_clamped);
        }
        const double rms = std::sqrt(sum_sq / static_cast<double>(rc));

        // Soft noise suppression scaling applied to background-level chunks
        const double target_gain = (rms < noise_floor * 1.45 && !in_speech) ? 0.35 : 1.0;
        expander_gain = 0.70 * expander_gain + 0.30 * target_gain;
        if (expander_gain < 0.98) {
            for (snd_pcm_sframes_t i = 0; i < rc; ++i) {
                clean_chunk[static_cast<size_t>(i)] = static_cast<int16_t>(
                    std::lround(static_cast<double>(clean_chunk[static_cast<size_t>(i)]) * expander_gain));
            }
        }

        if (muted_.load()) {
            in_speech = false;
            onset_chunks = 0;
            onset_miss = 0;
            voiced_chunks = 0;
            speech_chunks = 0;
            silent_chunks = 0;
            sum_voiced_rms = 0.0;
            peak_rms = 0.0;
            speech_active_.store(false);
            current_rms_.store(0.0);
            utterance.clear();
            preroll.clear();
            continue;
        }
        current_rms_.store(rms);

        // Initial 0.4s room noise floor calibration
        if (calib_frames < 20) {
            noise_floor = (calib_frames == 0) ? rms : (0.82 * noise_floor + 0.18 * rms);
            noise_floor = std::clamp(noise_floor, 0.002, 0.025);
            ++calib_frames;
            preroll.emplace_back(clean_chunk.begin(), clean_chunk.begin() + rc);
            if (preroll.size() > preroll_chunks) preroll.pop_front();
            continue;
        }

        const double start_thresh = std::max(cfg_.vad_rms_threshold, noise_floor * 2.05);
        const double cont_thresh = std::max(cfg_.vad_rms_threshold * 0.65, noise_floor * 1.45);
        const bool is_loud = in_speech ? (rms >= cont_thresh) : (rms >= start_thresh);

        if (!in_speech) {
            if (rms < start_thresh) {
                noise_floor = std::clamp(0.96 * noise_floor + 0.04 * rms, 0.002, 0.025);
                if (onset_chunks > 0) {
                    ++onset_miss;
                    if (onset_miss > 1) {
                        onset_chunks = 0;
                        onset_miss = 0;
                    }
                }
            } else {
                ++onset_chunks;
                onset_miss = 0;
            }
            preroll.emplace_back(clean_chunk.begin(), clean_chunk.begin() + rc);
            if (preroll.size() > preroll_chunks) preroll.pop_front();

            // Require 2 loud frames (within <=3 frames) so normal conversational speech triggers reliably
            if (onset_chunks >= 2) {
                in_speech = true;
                onset_chunks = 0;
                onset_miss = 0;
                speech_active_.store(true);
                silent_chunks = 0;
                speech_chunks = 0;
                voiced_chunks = 2;
                sum_voiced_rms = rms * 2.0;
                peak_rms = rms;
                utterance.clear();
                for (const auto& p : preroll) {
                    utterance.insert(utterance.end(), p.begin(), p.end());
                }
                preroll.clear();
            }
        } else {
            utterance.insert(utterance.end(), clean_chunk.begin(), clean_chunk.begin() + rc);
            ++speech_chunks;
            if (is_loud) {
                silent_chunks = 0;
                ++voiced_chunks;
                sum_voiced_rms += rms;
                peak_rms = std::max(peak_rms, rms);
            } else {
                ++silent_chunks;
            }

            if (silent_chunks >= silence_limit_chunks || speech_chunks >= max_chunks) {
                in_speech = false;
                speech_active_.store(false);

                // Trim excess trailing silence tail down to ~100ms for snappy end-of-turn latency
                if (silent_chunks > 5) {
                    const size_t trim_samples = static_cast<size_t>(silent_chunks - 5) * static_cast<size_t>(rc);
                    if (utterance.size() > trim_samples) {
                        utterance.resize(utterance.size() - trim_samples);
                    }
                }

                const double avg_voiced = (voiced_chunks > 0) ? (sum_voiced_rms / voiced_chunks) : 0.0;
                const double min_peak = std::max(0.018, noise_floor * 2.25);
                const double min_avg = std::max(0.011, noise_floor * 1.55);
                // Capture clear conversational speech (>=160ms voiced energy) while rejecting sharp clicks/breaths
                if (voiced_chunks >= 8 && peak_rms >= min_peak && avg_voiced >= min_avg && on_utterance_) {
                    std::cout << "[AudioCapture] Speech captured (voiced=" << (voiced_chunks * 20)
                              << "ms, peak=" << peak_rms << ", avg=" << avg_voiced
                              << ", floor=" << noise_floor << ")\n";
                    auto wav = encode_wav(utterance, rate);
                    on_utterance_(std::move(wav));
                }
                utterance.clear();
                silent_chunks = 0;
                speech_chunks = 0;
                voiced_chunks = 0;
                sum_voiced_rms = 0.0;
                peak_rms = 0.0;
            }
        }
    }

    if (pcm) {
        snd_pcm_close(pcm);
    }
}

}  // namespace ninja_robot
