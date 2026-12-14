#include "ninja_robot/audio/EdgeTTSClient.hpp"

#include <algorithm>
#include <arpa/inet.h>
#include <array>
#include <chrono>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <netdb.h>
#include <netinet/tcp.h>
#include <openssl/evp.h>
#include <openssl/rand.h>
#include <openssl/sha.h>
#include <openssl/ssl.h>
#include <sstream>
#include <sys/socket.h>
#include <thread>
#include <unistd.h>

namespace fs = std::filesystem;

namespace ninja_robot {
namespace {

constexpr const char* kEdgeHost = "speech.platform.bing.com";
constexpr const char* kTrustedToken = "6A5AA1D4EAFF4E9FB37E23D68491D6F4";
constexpr const char* kGecVersion = "2-143.0.3650.75";
constexpr const char* kUserAgent =
    "Mozilla/5.0 (Windows NT 10.0; Win64; x64) AppleWebKit/537.36 "
    "(KHTML, like Gecko) Chrome/143.0.0.0 Safari/537.36 Edg/143.0.0.0";
constexpr int64_t kWinEpochSec = 11644473600LL;

constexpr std::array<std::pair<uint32_t, uint32_t>, 14> kCs64Coeffs = {{
    {0xE82E91B1u, 0xB32700D0u},
    {0x44DE24C6u, 0x88DFF51Du},
    {0x3BEB65BCu, 0x29514038u},
    {0xC89C5933u, 0xB328CBDFu},
    {0x8D1EC211u, 0xD405B4D5u},
    {0x314EF5D5u, 0x26E55F3Cu},
    {0xE92491B1u, 0x607801C6u},
    {0xF0A5B9D5u, 0x82B2C1FBu},
    {0x06064CF3u, 0xFA51A3DAu},
    {0xDA79FA60u, 0x207CC464u},
    {0xBED20560u, 0x3C3C74F3u},
    {0x89F9C9F8u, 0xD2D14B61u},
    {0x35FA38C6u, 0xBB04A2C1u},
    {0xCB49E3C6u, 0xC5626167u},
}};

constexpr std::array<uint32_t, 64> kSha256RoundConsts = {
    0x428A2F98u, 0x71374491u, 0xB5C0FBCFu, 0xE9B5DBA5u, 0x3956C25Bu, 0x59F111F1u, 0x923F82A4u, 0xAB1C5ED5u,
    0xD807AA98u, 0x12835B01u, 0x243185BEu, 0x550C7DC3u, 0x72BE5D74u, 0x80DEB1FEu, 0xC9DC06A7u, 0xC19BF174u,
    0xE49B69C1u, 0xEFBE4786u, 0x0FC19DC6u, 0x240CA1CCu, 0x2DE92C6Fu, 0x4A7484AAu, 0x5CB0A9DCu, 0x76F988DAu,
    0x983E5152u, 0xA831C66Du, 0xB00327C8u, 0xBF597FC7u, 0xC6E00BF3u, 0xD5A79147u, 0x06CA6351u, 0x14292967u,
    0x27B70A85u, 0x2E1B2138u, 0x4D2C6DFCu, 0x53380D13u, 0x650A7354u, 0x766A0ABBu, 0x81C2C92Eu, 0x92722C85u,
    0xA2BFE8A1u, 0xA81A664Bu, 0xC24B8B70u, 0xC76C51A3u, 0xD192E819u, 0xD6990624u, 0xF40E3585u, 0x106AA070u,
    0x19A4C116u, 0x1E376C08u, 0x2748774Cu, 0x34B0BCB5u, 0x391C0CB3u, 0x4ED8AA4Au, 0x5B9CCA4Fu, 0x682E6FF3u,
    0x748F82EEu, 0x78A5636Fu, 0x84C87814u, 0x8CC70208u, 0x90BEFFFAu, 0xA4506CEBu, 0xBEF9A3F7u, 0xC67178F2u,
};

constexpr std::array<uint32_t, 8> kSha256Initial = {
    0x6A09E667u, 0xBB67AE85u, 0x3C6EF372u, 0xA54FF53Au,
    0x510E527Fu, 0x9B05688Cu, 0x1F83D9ABu, 0x5BE0CD19u,
};

constexpr std::array<uint32_t, 8> kSha256StateInit = {
    0xFD9FBEA2u, 0x91243CE7u, 0xBE499094u, 0xCD2E1E0Au,
    0x6C006F49u, 0x04BD35ABu, 0xFEB0A7E4u, 0x03EFFBD2u,
};

constexpr std::array<uint32_t, 14> kSha256Schedule = {
    0xEB24BF9Eu, 0x1558691Fu, 0xA0C09EE2u, 0x0CFA32BAu,
    0xA622EE8Cu, 0xD1DD9491u, 0xC0DD25A0u, 0xF9E70AB6u,
    0xF0C31573u, 0x7058CE4Eu, 0x7188E606u, 0x00E5AB33u,
    0xD258B060u, 0x72766564u,
};

inline uint32_t rotr32(uint32_t v, int n) {
    return (v >> n) | (v << (32 - n));
}

inline uint32_t rol16(uint32_t v) {
    return (v << 16) | (v >> 16);
}

inline uint32_t sigma0(uint32_t x) {
    return rotr32(x, 7) ^ rotr32(x, 18) ^ (x >> 3);
}

inline uint32_t sigma1(uint32_t x) {
    return rotr32(x, 17) ^ rotr32(x, 19) ^ (x >> 10);
}

std::array<uint8_t, 32> edge_sha256_digest(const std::string& data) {
    // Mirrors edge_tts drm.py _sha256_digest exact custom salt prefix
    uint32_t w[64]{};
    for (int i = 0; i < 14; ++i) w[i] = 0;
    w[14] = (static_cast<uint32_t>(static_cast<uint8_t>(data[0])) << 16) |
            (static_cast<uint32_t>(static_cast<uint8_t>(data[1])) << 8) |
            static_cast<uint32_t>(static_cast<uint8_t>(data[2]));
    w[15] = (static_cast<uint32_t>(static_cast<uint8_t>(data[3])) << 24) |
            (static_cast<uint32_t>(static_cast<uint8_t>(data[4])) << 16) |
            (static_cast<uint32_t>(static_cast<uint8_t>(data[5])) << 8) |
            static_cast<uint32_t>(static_cast<uint8_t>(data[6]));

    for (int i = 16; i < 30; ++i) {
        uint32_t val = kSha256Schedule[static_cast<size_t>(i - 16)];
        if (i - 2 >= 14) {
            uint32_t s1 = sigma1(w[i - 2]);
            if (i == 16) s1 ^= 0x000B92C0u;
            val += s1;
        }
        if (i - 7 >= 14) val += w[i - 7];
        if (i - 15 >= 14) {
            uint32_t s0 = sigma0(w[i - 15]);
            if (i == 29) s0 ^= 0x059C0B80u;
            val += s0;
        }
        w[i] = val;
    }
    w[30] = sigma1(w[28]) + w[23] + sigma0(w[15]) + w[14] + 0xC9DC06A7u - 0x9BDC06A7u;
    for (int i = 31; i < 64; ++i) {
        w[i] = sigma1(w[i - 2]) + w[i - 7] + sigma0(w[i - 15]) + w[i - 16];
    }

    auto run_rounds = [&](std::array<uint32_t, 8> st, int first_round, bool use_adj) {
        uint32_t a = st[0], b = st[1], c = st[2], d = st[3];
        uint32_t e = st[4], f = st[5], g = st[6], h = st[7];
        for (int i = first_round; i < 64; ++i) {
            uint32_t k = kSha256RoundConsts[static_cast<size_t>(i)];
            if (i == 14 && !use_adj) k = 0x9BDC06A7u;
            uint32_t s1 = rotr32(e, 6) ^ rotr32(e, 11) ^ rotr32(e, 25);
            uint32_t ch = (e & f) ^ ((~e) & g);
            uint32_t t1 = h + s1 + ch + k + w[i];
            uint32_t s0 = rotr32(a, 2) ^ rotr32(a, 13) ^ rotr32(a, 22);
            uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
            uint32_t t2 = s0 + maj;
            h = g; g = f; f = e; e = d + t1;
            d = c; c = b; b = a; a = t1 + t2;
        }
        return std::array<uint32_t, 8>{a, b, c, d, e, f, g, h};
    };

    auto wk0 = run_rounds(kSha256StateInit, 14, true);
    std::array<uint32_t, 8> state{};
    for (int i = 0; i < 8; ++i) state[static_cast<size_t>(i)] = kSha256Initial[static_cast<size_t>(i)] + wk0[static_cast<size_t>(i)];

    std::vector<uint8_t> padded(data.begin() + 7, data.end());
    const size_t length = 57 + data.size();
    padded.push_back(0x80);
    while ((padded.size() + 8) % 64 != 0) padded.push_back(0x00);
    const uint64_t bit_len = static_cast<uint64_t>(length) * 8ULL;
    for (int shift = 56; shift >= 0; shift -= 8) {
        padded.push_back(static_cast<uint8_t>((bit_len >> shift) & 0xFF));
    }

    for (size_t off = 0; off < padded.size(); off += 64) {
        for (int i = 0; i < 16; ++i) {
            size_t p = off + static_cast<size_t>(i) * 4;
            w[i] = (static_cast<uint32_t>(padded[p]) << 24) |
                   (static_cast<uint32_t>(padded[p + 1]) << 16) |
                   (static_cast<uint32_t>(padded[p + 2]) << 8) |
                   static_cast<uint32_t>(padded[p + 3]);
        }
        for (int i = 16; i < 64; ++i) {
            w[i] = sigma1(w[i - 2]) + w[i - 7] + sigma0(w[i - 15]) + w[i - 16];
        }
        auto wk = run_rounds(state, 0, false);
        for (int i = 0; i < 8; ++i) state[static_cast<size_t>(i)] += wk[static_cast<size_t>(i)];
    }

    std::array<uint8_t, 32> out{};
    for (int i = 0; i < 8; ++i) {
        uint32_t v = state[static_cast<size_t>(i)];
        out[static_cast<size_t>(i) * 4 + 0] = static_cast<uint8_t>((v >> 24) & 0xFF);
        out[static_cast<size_t>(i) * 4 + 1] = static_cast<uint8_t>((v >> 16) & 0xFF);
        out[static_cast<size_t>(i) * 4 + 2] = static_cast<uint8_t>((v >> 8) & 0xFF);
        out[static_cast<size_t>(i) * 4 + 3] = static_cast<uint8_t>(v & 0xFF);
    }
    return out;
}

std::pair<uint32_t, uint32_t> cs64_digest(const std::string& data, const std::array<uint8_t, 32>& digest) {
    auto le32 = [&](const uint8_t* p) -> uint32_t {
        return static_cast<uint32_t>(p[0]) |
               (static_cast<uint32_t>(p[1]) << 8) |
               (static_cast<uint32_t>(p[2]) << 16) |
               (static_cast<uint32_t>(p[3]) << 24);
    };
    uint32_t key_a = le32(&digest[0]) | 1u;
    uint32_t key_b = le32(&digest[4]) | 1u;
    uint32_t fac_a = key_a * 0x82893933u;
    uint32_t fac_b = key_b * 0x82893933u;

    std::vector<uint32_t> terms;
    std::vector<uint32_t> offsets;
    for (size_t i = 0; i < kCs64Coeffs.size(); ++i) {
        terms.push_back(kCs64Coeffs[i].first * ((i % 2 == 0) ? fac_a : fac_b));
        offsets.push_back(kCs64Coeffs[i].second);
    }

    std::vector<uint8_t> buf;
    buf.push_back(0x00);
    buf.insert(buf.end(), data.begin(), data.end());
    while (buf.size() % 4 != 0) buf.push_back(0x00);
    std::vector<uint32_t> words;
    for (size_t i = 0; i < buf.size(); i += 4) {
        words.push_back(le32(&buf[i]));
    }
    if (words.size() % 2 != 0) words.push_back(0u);

    for (size_t i = 0; i < words.size(); ++i) {
        uint32_t w = words[i];
        uint32_t term = w * ((i % 2 == 0) ? key_a : key_b);
        uint32_t off = rol16(w) * ((i % 2 == 0) ? 0xEF0569FBu : 0xC31713DBu);
        if (i == 0) {
            term += 0xF2F90B1Au * fac_a;
            off += 0x0B1A0000u;
        }
        terms.push_back(term);
        offsets.push_back(off);
    }

    uint32_t swap_acc = 0, swap_last = 0, state = 0, acc = 0;
    for (size_t i = 0; i < terms.size(); i += 2) {
        uint32_t x = terms[i], y = terms[i + 1];
        uint32_t t = rol16(offsets[i] + x);
        uint32_t q = t * 0x76F50F34u;
        swap_acc += rol16(q) * 0xC3EFEA97u + q;

        t = rol16(offsets[i + 1] + y);
        q = t * 0x1881CE3Cu;
        swap_last = rol16(q) * 0x35BD1EC9u + q;
        swap_acc += swap_last;

        state = state * key_a + x;
        state = rol16(state) * 0xCF98B111u;
        state = rol16(state) * 0x87085B9Fu;
        state = rol16(state) * 0x12CEB96Du;
        state = rol16(state) * 0x257E1D83u;
        acc += state;

        t = state * key_b + y;
        t = rol16(t) * 0xA27416F5u;
        t = rol16(t) * 0xD38396FFu;
        state = rol16(rol16(t) * 0x7C932B89u) * 0xBFA49F69u;
        acc += state;
    }
    return {swap_last ^ state, swap_acc ^ acc};
}

std::string to_hex_upper(const uint8_t* data, size_t len) {
    std::ostringstream oss;
    oss << std::uppercase << std::hex << std::setfill('0');
    for (size_t i = 0; i < len; ++i) oss << std::setw(2) << static_cast<int>(data[i]);
    return oss.str();
}

std::string base64_encode(const uint8_t* data, size_t len) {
    std::string out(((len + 2) / 3) * 4, '\0');
    int out_len = EVP_EncodeBlock(reinterpret_cast<unsigned char*>(out.data()), data, static_cast<int>(len));
    out.resize(static_cast<size_t>(out_len));
    return out;
}

bool ssl_read_exact(SSL* ssl, void* buf, size_t len) {
    uint8_t* p = static_cast<uint8_t*>(buf);
    size_t got = 0;
    while (got < len) {
        int r = SSL_read(ssl, p + got, static_cast<int>(len - got));
        if (r <= 0) return false;
        got += static_cast<size_t>(r);
    }
    return true;
}

bool send_ws_text(SSL* ssl, const std::string& text) {
    std::vector<uint8_t> frame;
    frame.push_back(0x81);
    const size_t n = text.size();
    if (n < 126) {
        frame.push_back(static_cast<uint8_t>(0x80u | n));
    } else if (n < 65536) {
        frame.push_back(0x80u | 126u);
        frame.push_back(static_cast<uint8_t>((n >> 8) & 0xFF));
        frame.push_back(static_cast<uint8_t>(n & 0xFF));
    } else {
        frame.push_back(0x80u | 127u);
        for (int shift = 56; shift >= 0; shift -= 8) {
            frame.push_back(static_cast<uint8_t>((static_cast<uint64_t>(n) >> shift) & 0xFF));
        }
    }
    uint8_t mask[4];
    RAND_bytes(mask, 4);
    frame.insert(frame.end(), mask, mask + 4);
    const size_t hdr_len = frame.size();
    frame.resize(hdr_len + n);
    for (size_t i = 0; i < n; ++i) {
        frame[hdr_len + i] = static_cast<uint8_t>(text[i]) ^ mask[i % 4];
    }
    return SSL_write(ssl, frame.data(), static_cast<int>(frame.size())) == static_cast<int>(frame.size());
}

std::string iso_timestamp_now() {
    auto now = std::chrono::system_clock::now();
    std::time_t tt = std::chrono::system_clock::to_time_t(now);
    std::tm tm{};
    gmtime_r(&tt, &tm);
    char buf[64];
    std::strftime(buf, sizeof(buf), "%Y-%m-%dT%H:%M:%S.000Z", &tm);
    return std::string(buf);
}

double parse_http_date(const std::string& date_str) {
    std::tm tm{};
    if (!strptime(date_str.c_str(), "%a, %d %b %Y %H:%M:%S", &tm)) return 0.0;
    return static_cast<double>(timegm(&tm));
}

}  // namespace

EdgeTTSClient::EdgeTTSClient(const RobotConfig& cfg) : cfg_(cfg) {
    SSL_CTX* ctx = SSL_CTX_new(TLS_client_method());
    if (ctx) {
        SSL_CTX_set_default_verify_paths(ctx);
        SSL_CTX_set_session_cache_mode(ctx, SSL_SESS_CACHE_CLIENT);
    }
    ssl_ctx_ = ctx;
}

EdgeTTSClient::~EdgeTTSClient() {
    if (ssl_session_) {
        SSL_SESSION_free(static_cast<SSL_SESSION*>(ssl_session_));
        ssl_session_ = nullptr;
    }
    if (ssl_ctx_) {
        SSL_CTX_free(static_cast<SSL_CTX*>(ssl_ctx_));
        ssl_ctx_ = nullptr;
    }
}

void EdgeTTSClient::warmup() {
    {
        std::lock_guard<std::mutex> lk(dns_mu_);
        addrinfo hints{};
        hints.ai_family = AF_INET;
        hints.ai_socktype = SOCK_STREAM;
        addrinfo* res = nullptr;
        if (getaddrinfo(kEdgeHost, "443", &hints, &res) == 0 && res) {
            cached_addrs_.clear();
            for (auto* p = res; p; p = p->ai_next) {
                if (p->ai_addrlen <= sizeof(CachedEndpoint::addr_buf)) {
                    CachedEndpoint ep;
                    ep.family = p->ai_family;
                    ep.socktype = p->ai_socktype;
                    ep.protocol = p->ai_protocol;
                    ep.addr_len = static_cast<size_t>(p->ai_addrlen);
                    std::memcpy(ep.addr_buf, p->ai_addr, ep.addr_len);
                    cached_addrs_.push_back(ep);
                }
            }
            freeaddrinfo(res);
            dns_cached_at_ = std::chrono::steady_clock::now();
        }
        if (cached_addrs_.empty()) {
            for (const char* fb_ip : {"150.171.27.10", "150.171.28.10"}) {
                sockaddr_in sa{};
                sa.sin_family = AF_INET;
                sa.sin_port = htons(443);
                if (inet_pton(AF_INET, fb_ip, &sa.sin_addr) == 1) {
                    CachedEndpoint ep;
                    ep.family = AF_INET;
                    ep.socktype = SOCK_STREAM;
                    ep.protocol = IPPROTO_TCP;
                    ep.addr_len = sizeof(sa);
                    std::memcpy(ep.addr_buf, &sa, sizeof(sa));
                    cached_addrs_.push_back(ep);
                }
            }
            dns_cached_at_ = std::chrono::steady_clock::now();
        }
    }
    // Probe all endpoints in parallel (full TCP+TLS handshake) and rank fastest-first
    std::vector<CachedEndpoint> addrs;
    {
        std::lock_guard<std::mutex> lk(dns_mu_);
        addrs = cached_addrs_;
    }
    if (!addrs.empty() && ssl_ctx_) {
        struct ProbeRes {
            CachedEndpoint ep;
            long long ms = 999999;
            SSL_SESSION* sess = nullptr;
            std::string ip;
        };
        std::vector<ProbeRes> probes(addrs.size());
        std::vector<std::thread> workers;
        for (size_t i = 0; i < addrs.size(); ++i) {
            probes[i].ep = addrs[i];
            auto* sa = reinterpret_cast<const sockaddr_in*>(addrs[i].addr_buf);
            char ipbuf[INET_ADDRSTRLEN]{};
            inet_ntop(AF_INET, &sa->sin_addr, ipbuf, sizeof(ipbuf));
            probes[i].ip = ipbuf;
            workers.emplace_back([&, i]() {
                const auto& ep = probes[i].ep;
                int sock = socket(ep.family, ep.socktype, ep.protocol);
                if (sock < 0) return;
                timeval tv{3, 0};
                setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
                setsockopt(sock, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
                int nd = 1;
                setsockopt(sock, IPPROTO_TCP, TCP_NODELAY, &nd, sizeof(nd));
                const auto t0 = std::chrono::steady_clock::now();
                if (connect(sock, reinterpret_cast<const sockaddr*>(ep.addr_buf),
                            static_cast<socklen_t>(ep.addr_len)) == 0) {
                    SSL* ssl = SSL_new(static_cast<SSL_CTX*>(ssl_ctx_));
                    SSL_set_tlsext_host_name(ssl, kEdgeHost);
                    SSL_set_fd(ssl, sock);
                    if (SSL_connect(ssl) > 0) {
                        probes[i].ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                            std::chrono::steady_clock::now() - t0).count();
                        probes[i].sess = SSL_get1_session(ssl);
                    }
                    SSL_free(ssl);
                }
                close(sock);
            });
        }
        for (auto& w : workers) w.join();
        std::sort(probes.begin(), probes.end(),
                  [](const ProbeRes& a, const ProbeRes& b) { return a.ms < b.ms; });
        {
            std::lock_guard<std::mutex> lk(dns_mu_);
            cached_addrs_.clear();
            for (auto& p : probes) cached_addrs_.push_back(p.ep);
            if (!probes.empty() && probes[0].sess) {
                if (ssl_session_) SSL_SESSION_free(static_cast<SSL_SESSION*>(ssl_session_));
                ssl_session_ = probes[0].sess;
                probes[0].sess = nullptr;
                std::cout << "[EdgeTTS] Ranked fastest TLS endpoint: " << probes[0].ip
                          << " (" << probes[0].ms << " ms)\n";
            }
        }
        for (auto& p : probes) {
            if (p.sess) SSL_SESSION_free(p.sess);
        }
    }
}

std::string EdgeTTSClient::generate_sec_ms_gec_v2(double clock_skew_sec) {
    const double now_unix =
        std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count() +
        clock_skew_sec;
    int64_t ticks = static_cast<int64_t>(now_unix) + kWinEpochSec;
    ticks -= ticks % 300;
    const uint64_t ticks_100ns = static_cast<uint64_t>(ticks) * 10000000ULL;
    const std::string payload = std::to_string(ticks_100ns) + kTrustedToken;
    const auto digest = edge_sha256_digest(payload);
    const auto cs = cs64_digest(payload, digest);
    uint8_t cs_bytes[8] = {
        static_cast<uint8_t>(cs.first & 0xFF), static_cast<uint8_t>((cs.first >> 8) & 0xFF),
        static_cast<uint8_t>((cs.first >> 16) & 0xFF), static_cast<uint8_t>((cs.first >> 24) & 0xFF),
        static_cast<uint8_t>(cs.second & 0xFF), static_cast<uint8_t>((cs.second >> 8) & 0xFF),
        static_cast<uint8_t>((cs.second >> 16) & 0xFF), static_cast<uint8_t>((cs.second >> 24) & 0xFF),
    };
    return to_hex_upper(cs_bytes, 8) + "-" + to_hex_upper(digest.data(), 32);
}

std::string EdgeTTSClient::generate_muid() {
    uint8_t bytes[16];
    RAND_bytes(bytes, sizeof(bytes));
    return to_hex_upper(bytes, sizeof(bytes));
}

std::string EdgeTTSClient::generate_uuid_hex() {
    uint8_t bytes[16];
    RAND_bytes(bytes, sizeof(bytes));
    std::ostringstream oss;
    oss << std::hex << std::setfill('0');
    for (int i = 0; i < 16; ++i) oss << std::setw(2) << static_cast<int>(bytes[i]);
    return oss.str();
}

std::string EdgeTTSClient::escape_xml(const std::string& text) {
    std::string out;
    out.reserve(text.size() + 16);
    for (char c : text) {
        switch (c) {
            case '&': out += "&amp;"; break;
            case '<': out += "&lt;"; break;
            case '>': out += "&gt;"; break;
            case '"': out += "&quot;"; break;
            case '\'': out += "&apos;"; break;
            default: out.push_back(c); break;
        }
    }
    return out;
}

std::string EdgeTTSClient::sha256_hex(const std::string& data) {
    uint8_t digest[SHA256_DIGEST_LENGTH];
    SHA256(reinterpret_cast<const uint8_t*>(data.data()), data.size(), digest);
    return to_hex_upper(digest, SHA256_DIGEST_LENGTH);
}

bool EdgeTTSClient::fetch_from_edge_ws(const std::string& text, const std::string& voice_name,
                                       std::vector<uint8_t>& out_mp3,
                                       std::string& out_error, int& out_http_status,
                                       std::string& out_server_date) {
    out_mp3.clear();
    out_http_status = 0;

    std::vector<CachedEndpoint> addrs;
    {
        std::lock_guard<std::mutex> lk(dns_mu_);
        const auto age = std::chrono::duration_cast<std::chrono::seconds>(
            std::chrono::steady_clock::now() - dns_cached_at_).count();
        if (cached_addrs_.empty() || age > 900) {
            addrinfo hints{};
            hints.ai_family = AF_INET;
            hints.ai_socktype = SOCK_STREAM;
            addrinfo* res = nullptr;
            if (getaddrinfo(kEdgeHost, "443", &hints, &res) == 0 && res) {
                std::vector<CachedEndpoint> fresh;
                for (auto* p = res; p; p = p->ai_next) {
                    if (p->ai_addrlen <= sizeof(CachedEndpoint::addr_buf)) {
                        CachedEndpoint ep;
                        ep.family = p->ai_family;
                        ep.socktype = p->ai_socktype;
                        ep.protocol = p->ai_protocol;
                        ep.addr_len = static_cast<size_t>(p->ai_addrlen);
                        std::memcpy(ep.addr_buf, p->ai_addr, ep.addr_len);
                        fresh.push_back(ep);
                    }
                }
                freeaddrinfo(res);
                if (!fresh.empty()) {
                    cached_addrs_ = std::move(fresh);
                    dns_cached_at_ = std::chrono::steady_clock::now();
                }
            }
            if (cached_addrs_.empty()) {
                for (const char* fb_ip : {"150.171.28.10", "150.171.27.10"}) {
                    sockaddr_in sa{};
                    sa.sin_family = AF_INET;
                    sa.sin_port = htons(443);
                    if (inet_pton(AF_INET, fb_ip, &sa.sin_addr) == 1) {
                        CachedEndpoint ep;
                        ep.family = AF_INET;
                        ep.socktype = SOCK_STREAM;
                        ep.protocol = IPPROTO_TCP;
                        ep.addr_len = sizeof(sa);
                        std::memcpy(ep.addr_buf, &sa, sizeof(sa));
                        cached_addrs_.push_back(ep);
                    }
                }
            }
        }
        addrs = cached_addrs_;
    }
    if (addrs.empty()) {
        out_error = "DNS resolution failed for speech.platform.bing.com";
        return false;
    }

    // Connect to the highest-ranked endpoint (never blind round-robin onto slow IPs);
    // fall back to alternate cached IPs if primary connect fails.
    int sock = -1;
    for (size_t k = 0; k < addrs.size() && sock < 0; ++k) {
        const auto& ep = addrs[k];
        int fd = socket(ep.family, ep.socktype, ep.protocol);
        if (fd < 0) continue;
        timeval tv{4, 0};
        setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
        setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
        int nd = 1;
        setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &nd, sizeof(nd));
        if (connect(fd, reinterpret_cast<const sockaddr*>(ep.addr_buf),
                    static_cast<socklen_t>(ep.addr_len)) == 0) {
            sock = fd;
            break;
        }
        close(fd);
    }
    if (sock < 0) {
        {
            std::lock_guard<std::mutex> lk(dns_mu_);
            if (cached_addrs_.size() > 1) {
                std::rotate(cached_addrs_.begin(), cached_addrs_.begin() + 1, cached_addrs_.end());
            }
        }
        out_error = "TCP connect failed";
        return false;
    }

    SSL_CTX* ctx = static_cast<SSL_CTX*>(ssl_ctx_);
    if (!ctx) {
        close(sock);
        out_error = "SSL_CTX not available";
        return false;
    }
    SSL* ssl = SSL_new(ctx);
    SSL_set_tlsext_host_name(ssl, kEdgeHost);
    SSL_set_fd(ssl, sock);
    {
        std::lock_guard<std::mutex> lk(dns_mu_);
        if (ssl_session_) {
            SSL_set_session(ssl, static_cast<SSL_SESSION*>(ssl_session_));
        }
    }

    if (SSL_connect(ssl) <= 0) {
        SSL_free(ssl);
        close(sock);
        {
            std::lock_guard<std::mutex> lk(dns_mu_);
            if (cached_addrs_.size() > 1) {
                std::rotate(cached_addrs_.begin(), cached_addrs_.begin() + 1, cached_addrs_.end());
            }
            if (ssl_session_) {
                SSL_SESSION_free(static_cast<SSL_SESSION*>(ssl_session_));
                ssl_session_ = nullptr;
            }
        }
        out_error = "TLS handshake failed";
        return false;
    }
    {
        timeval tv{7, 0};
        setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
        setsockopt(sock, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
    }
    {
        std::lock_guard<std::mutex> lk(dns_mu_);
        SSL_SESSION* fresh = SSL_get1_session(ssl);
        if (fresh) {
            if (ssl_session_) SSL_SESSION_free(static_cast<SSL_SESSION*>(ssl_session_));
            ssl_session_ = fresh;
        }
    }

    const std::string gec = generate_sec_ms_gec_v2(clock_skew_sec_.load());
    const std::string muid = generate_muid();
    const std::string conn_id = generate_uuid_hex();
    uint8_t key_raw[16];
    RAND_bytes(key_raw, sizeof(key_raw));
    const std::string ws_key = base64_encode(key_raw, sizeof(key_raw));

    std::ostringstream req;
    req << "GET /consumer/speech/synthesize/readaloud/edge/v1"
        << "?TrustedClientToken=" << kTrustedToken
        << "&Sec-MS-GEC=" << gec
        << "&Sec-MS-GEC-Version=" << kGecVersion
        << "&ConnectionId=" << conn_id << " HTTP/1.1\r\n"
        << "Host: " << kEdgeHost << "\r\n"
        << "Upgrade: websocket\r\n"
        << "Connection: Upgrade\r\n"
        << "Sec-WebSocket-Key: " << ws_key << "\r\n"
        << "Sec-WebSocket-Version: 13\r\n"
        << "Pragma: no-cache\r\nCache-Control: no-cache\r\n"
        << "Origin: chrome-extension://jdiccldimpdaibmpdkjnbmckianbfold\r\n"
        << "User-Agent: " << kUserAgent << "\r\n"
        << "Cookie: muid=" << muid << ";\r\n\r\n";

    const std::string req_str = req.str();
    SSL_write(ssl, req_str.data(), static_cast<int>(req_str.size()));

    std::string resp_hdr;
    char ch = 0;
    while (resp_hdr.size() < 8192) {
        if (SSL_read(ssl, &ch, 1) <= 0) break;
        resp_hdr.push_back(ch);
        if (resp_hdr.size() >= 4 && resp_hdr.compare(resp_hdr.size() - 4, 4, "\r\n\r\n") == 0) break;
    }

    auto sp = resp_hdr.find(' ');
    if (sp != std::string::npos && sp + 4 <= resp_hdr.size()) {
        try { out_http_status = std::stoi(resp_hdr.substr(sp + 1, 3)); } catch (...) {}
    }
    auto dpos = resp_hdr.find("Date:");
    if (dpos == std::string::npos) dpos = resp_hdr.find("date:");
    if (dpos != std::string::npos) {
        auto eol = resp_hdr.find("\r\n", dpos);
        if (eol != std::string::npos) {
            out_server_date = resp_hdr.substr(dpos + 5, eol - (dpos + 5));
        }
    }

    if (out_http_status != 101) {
        out_error = "Edge TTS WebSocket HTTP " + std::to_string(out_http_status);
        SSL_shutdown(ssl);
        SSL_free(ssl);
        close(sock);
        return false;
    }

    const std::string ts = iso_timestamp_now();
    const std::string speech_cfg =
        "X-Timestamp:" + ts + "\r\n"
        "Content-Type:application/json; charset=utf-8\r\n"
        "Path:speech.config\r\n\r\n"
        "{\"context\":{\"synthesis\":{\"audio\":{\"metadataoptions\":"
        "{\"sentenceBoundaryEnabled\":\"false\",\"wordBoundaryEnabled\":\"false\"},"
        "\"outputFormat\":\"audio-24khz-48kbitrate-mono-mp3\"}}}}";
    send_ws_text(ssl, speech_cfg);

    const std::string active_voice = voice_name.empty() ? cfg_.tts_voice : voice_name;
    const std::string lang = active_voice.size() >= 5 ? active_voice.substr(0, 5) : "hi-IN";
    const std::string req_id = generate_uuid_hex();
    const std::string ssml =
        "X-RequestId:" + req_id + "\r\n"
        "Content-Type:application/ssml+xml\r\n"
        "X-Timestamp:" + ts + "\r\n"
        "Path:ssml\r\n\r\n"
        "<speak version='1.0' xmlns='http://www.w3.org/2001/10/synthesis' xml:lang='" + lang + "'>"
        "<voice name='" + active_voice + "'>"
        "<prosody pitch='" + cfg_.tts_pitch + "' rate='" + cfg_.tts_rate + "' volume='+0%'>" +
        escape_xml(text) + "</prosody></voice></speak>";
    send_ws_text(ssl, ssml);

    while (true) {
        uint8_t hdr2[2];
        if (!ssl_read_exact(ssl, hdr2, 2)) break;
        const uint8_t opcode = hdr2[0] & 0x0Fu;
        uint64_t payload_len = hdr2[1] & 0x7Fu;
        if (payload_len == 126) {
            uint8_t ext[2];
            if (!ssl_read_exact(ssl, ext, 2)) break;
            payload_len = (static_cast<uint64_t>(ext[0]) << 8) | ext[1];
        } else if (payload_len == 127) {
            uint8_t ext[8];
            if (!ssl_read_exact(ssl, ext, 8)) break;
            payload_len = 0;
            for (int i = 0; i < 8; ++i) payload_len = (payload_len << 8) | ext[i];
        }

        std::vector<uint8_t> payload(static_cast<size_t>(payload_len));
        if (payload_len > 0 && !ssl_read_exact(ssl, payload.data(), static_cast<size_t>(payload_len))) {
            break;
        }

        if (opcode == 1) {
            std::string msg(payload.begin(), payload.end());
            if (msg.find("Path:turn.end") != std::string::npos) break;
        } else if (opcode == 2 && payload.size() > 2) {
            uint16_t bin_hdr_len = (static_cast<uint16_t>(payload[0]) << 8) | payload[1];
            if (2u + bin_hdr_len <= payload.size()) {
                out_mp3.insert(out_mp3.end(), payload.begin() + 2 + bin_hdr_len, payload.end());
            }
        } else if (opcode == 8) {
            break;
        }
    }

    SSL_shutdown(ssl);
    SSL_free(ssl);
    close(sock);

    if (out_mp3.empty()) {
        out_error = "No audio received from Edge TTS";
        return false;
    }
    return true;
}

bool EdgeTTSClient::synthesize_mp3(const std::string& text, std::vector<uint8_t>& out_mp3,
                                   std::string& out_error, bool use_cache,
                                   const std::string& voice_override) {
    if (text.empty()) {
        out_error = "Empty TTS text";
        return false;
    }

    const std::string active_voice = voice_override.empty() ? cfg_.tts_voice : voice_override;
    const std::string cache_key = sha256_hex(active_voice + "|" + cfg_.tts_rate + "|" + text);
    const fs::path cache_file = fs::path(cfg_.tts_cache_dir) / (cache_key + ".mp3");

    if (use_cache && fs::exists(cache_file)) {
        std::ifstream in(cache_file, std::ios::binary);
        if (in.is_open()) {
            out_mp3.assign(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
            if (!out_mp3.empty()) return true;
        }
    }

    int status = 0;
    std::string server_date;
    bool ok = false;
    for (int attempt = 0; attempt < 3; ++attempt) {
        ok = fetch_from_edge_ws(text, active_voice, out_mp3, out_error, status, server_date);
        if (ok) break;
        if (status == 403 && !server_date.empty()) {
            const double server_ts = parse_http_date(server_date);
            if (server_ts > 0.0) {
                const double local_ts =
                    std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
                clock_skew_sec_.store(server_ts - local_ts);
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(150));
    }

    if (ok && use_cache && !out_mp3.empty()) {
        try {
            fs::create_directories(cfg_.tts_cache_dir);
            std::ofstream out(cache_file, std::ios::binary);
            out.write(reinterpret_cast<const char*>(out_mp3.data()),
                      static_cast<std::streamsize>(out_mp3.size()));
        } catch (...) {}
    }
    return ok;
}

}  // namespace ninja_robot
