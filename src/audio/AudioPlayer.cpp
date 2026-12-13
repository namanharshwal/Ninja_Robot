#include "ninja_robot/audio/AudioPlayer.hpp"

#include <alsa/asoundlib.h>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <mpg123.h>

namespace ninja_robot {

AudioPlayer::AudioPlayer(const RobotConfig& cfg) : cfg_(cfg) {
    mpg123_init();
}

AudioPlayer::~AudioPlayer() {
    stop_playback();
}

void AudioPlayer::stop_playback() {
    cancel_.store(true);
}

bool AudioPlayer::play_mp3_blocking(const std::vector<uint8_t>& mp3_data,
                                    const std::function<void(double rms)>& on_amplitude) {
    if (mp3_data.empty()) return false;

    cancel_.store(false);
    playing_.store(true);

    int err = MPG123_OK;
    mpg123_handle* mh = mpg123_new(nullptr, &err);
    if (!mh) {
        playing_.store(false);
        return false;
    }

    mpg123_param(mh, MPG123_ADD_FLAGS, MPG123_QUIET, 0);
    mpg123_open_feed(mh);
    mpg123_feed(mh, mp3_data.data(), mp3_data.size());

    long rate = 24000;
    int channels = 1;
    int encoding = MPG123_ENC_SIGNED_16;
    std::vector<int16_t> pcm_all;
    uint8_t dec_buf[8192];

    while (!cancel_.load()) {
        size_t done = 0;
        int rc = mpg123_read(mh, dec_buf, sizeof(dec_buf), &done);
        if (rc == MPG123_NEW_FORMAT) {
            mpg123_getformat(mh, &rate, &channels, &encoding);
            continue;
        }
        if (done > 0) {
            const size_t n_samples = done / sizeof(int16_t);
            const int16_t* s = reinterpret_cast<const int16_t*>(dec_buf);
            pcm_all.insert(pcm_all.end(), s, s + n_samples);
        }
        if (rc == MPG123_DONE || rc == MPG123_NEED_MORE || rc < 0) {
            break;
        }
    }
    mpg123_close(mh);
    mpg123_delete(mh);

    if (pcm_all.empty() || cancel_.load()) {
        if (on_amplitude) on_amplitude(0.0);
        playing_.store(false);
        return false;
    }

    snd_pcm_t* pcm = nullptr;
    std::vector<std::string> candidates;
    if (!cfg_.audio_playback_device.empty() &&
        cfg_.audio_playback_device != "auto" &&
        cfg_.audio_playback_device != "default") {
        candidates.push_back(cfg_.audio_playback_device);
    }
    candidates.push_back("default");
    candidates.push_back("plughw:CARD=Headphones,DEV=0");
    candidates.push_back("plughw:CARD=vc4hdmi0,DEV=0");
    candidates.push_back("plughw:CARD=vc4hdmi1,DEV=0");

    std::string opened_dev;
    for (const auto& dev : candidates) {
        if (snd_pcm_open(&pcm, dev.c_str(), SND_PCM_STREAM_PLAYBACK, 0) == 0) {
            if (snd_pcm_set_params(pcm, SND_PCM_FORMAT_S16_LE, SND_PCM_ACCESS_RW_INTERLEAVED,
                                   static_cast<unsigned int>(channels), static_cast<unsigned int>(rate),
                                   1, 45000) == 0) {
                opened_dev = dev;
                break;
            }
            snd_pcm_close(pcm);
            pcm = nullptr;
        }
    }

    static std::string last_logged_dev;
    if (pcm && opened_dev != last_logged_dev) {
        last_logged_dev = opened_dev;
        std::cout << "[AudioPlayer] Playback routed via ALSA device: " << opened_dev << "\n";
    }

    if (!pcm) {
        std::cerr << "[AudioPlayer] Failed opening any ALSA playback device\n";
        if (on_amplitude) on_amplitude(0.0);
        playing_.store(false);
        return false;
    }

    // Play in 25ms chunks so mouth lip-sync RMS updates smoothly at ~40 Hz
    const size_t chunk_frames = static_cast<size_t>(std::max(256L, rate / 40));
    const size_t chunk_samples = chunk_frames * static_cast<size_t>(channels);

    for (size_t off = 0; off < pcm_all.size() && !cancel_.load(); off += chunk_samples) {
        const size_t n_samp = std::min(chunk_samples, pcm_all.size() - off);
        const snd_pcm_uframes_t frames = static_cast<snd_pcm_uframes_t>(n_samp / static_cast<size_t>(channels));

        if (on_amplitude) {
            double sq = 0.0;
            for (size_t i = 0; i < n_samp; ++i) {
                const double v = static_cast<double>(pcm_all[off + i]) / 32768.0;
                sq += v * v;
            }
            const double rms = std::min(1.0, std::sqrt(sq / static_cast<double>(n_samp)) * 3.8);
            on_amplitude(rms);
        }

        snd_pcm_sframes_t written = snd_pcm_writei(pcm, &pcm_all[off], frames);
        if (written < 0) {
            snd_pcm_recover(pcm, static_cast<int>(written), 1);
        }
    }

    if (!cancel_.load()) {
        snd_pcm_drain(pcm);
    } else {
        snd_pcm_drop(pcm);
    }
    snd_pcm_close(pcm);

    if (on_amplitude) on_amplitude(0.0);
    playing_.store(false);
    return true;
}

}  // namespace ninja_robot
