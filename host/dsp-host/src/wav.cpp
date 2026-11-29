// wav.cpp -- see wav.hpp
#include "wav.hpp"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <stdexcept>

namespace amyx_dsp {

static uint32_t le32(const uint8_t *p) { return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24; }
static uint16_t le16(const uint8_t *p) { return (uint16_t)(p[0] | p[1] << 8); }

Wav wav_read(const std::string &path)
{
    FILE *f = fopen(path.c_str(), "rb");
    if (!f)
        throw std::runtime_error("cannot open " + path);
    std::vector<uint8_t> d;
    uint8_t buf[65536];
    size_t n;
    while ((n = fread(buf, 1, sizeof buf, f)) > 0)
        d.insert(d.end(), buf, buf + n);
    fclose(f);
    if (d.size() < 12 || memcmp(d.data(), "RIFF", 4) || memcmp(d.data() + 8, "WAVE", 4))
        throw std::runtime_error(path + ": not a RIFF/WAVE file");
    unsigned fmt = 0, chans = 0, bits = 0;
    Wav w;
    size_t pos = 12;
    const uint8_t *data = nullptr;
    size_t data_len = 0;
    while (pos + 8 <= d.size()) {
        uint32_t len = le32(&d[pos + 4]);
        const uint8_t *c = &d[pos + 8];
        if (pos + 8 + len > d.size())
            len = (uint32_t)(d.size() - pos - 8);
        if (!memcmp(&d[pos], "fmt ", 4) && len >= 16) {
            fmt = le16(c);
            chans = le16(c + 2);
            w.rate = le32(c + 4);
            bits = le16(c + 14);
            if (fmt == 0xFFFE && len >= 26)
                fmt = le16(c + 24);   // WAVE_FORMAT_EXTENSIBLE: subformat GUID's first 2 bytes
        } else if (!memcmp(&d[pos], "data", 4)) {
            data = c;
            data_len = len;
        }
        pos += 8 + len + (len & 1);
    }
    if (!data || !chans)
        throw std::runtime_error(path + ": no fmt/data chunk");
    if (!((fmt == 1 && (bits == 16 || bits == 24 || bits == 32)) || (fmt == 3 && bits == 32)))
        throw std::runtime_error(path + ": unsupported format (PCM 16/24/32 or float 32)");
    size_t bps = bits / 8, frames = data_len / (bps * chans);
    w.ch.assign(chans, std::vector<float>(frames));
    for (size_t i = 0; i < frames; i++)
        for (unsigned c = 0; c < chans; c++) {
            const uint8_t *p = data + (i * chans + c) * bps;
            float v;
            if (fmt == 3) {
                memcpy(&v, p, 4);
            } else if (bits == 16) {
                v = (float)(int16_t)le16(p) / 32768.0f;
            } else if (bits == 24) {
                int32_t x = (int32_t)((uint32_t)p[0] << 8 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 24) >> 8;
                v = (float)x / 8388608.0f;
            } else {
                v = (float)((double)(int32_t)le32(p) / 2147483648.0);
            }
            w.ch[c][i] = v;
        }
    return w;
}

static void put(FILE *f, uint32_t v, int n)
{
    for (int i = 0; i < n; i++)
        fputc((int)((v >> (8 * i)) & 0xff), f);
}

void wav_write(const std::string &path, const Wav &w, bool float32)
{
    FILE *f = fopen(path.c_str(), "wb");
    if (!f)
        throw std::runtime_error("cannot write " + path);
    unsigned chans = (unsigned)w.ch.size(), bps = float32 ? 4 : 2;
    uint32_t data = (uint32_t)(w.frames() * chans * bps);
    fwrite("RIFF", 1, 4, f);
    put(f, 36 + data, 4);
    fwrite("WAVEfmt ", 1, 8, f);
    put(f, 16, 4);
    put(f, float32 ? 3 : 1, 2);
    put(f, chans, 2);
    put(f, w.rate, 4);
    put(f, w.rate * chans * bps, 4);
    put(f, chans * bps, 2);
    put(f, bps * 8, 2);
    fwrite("data", 1, 4, f);
    put(f, data, 4);
    for (size_t i = 0; i < w.frames(); i++)
        for (unsigned c = 0; c < chans; c++) {
            float v = w.ch[c][i];
            if (float32) {
                fwrite(&v, 4, 1, f);
            } else {
                float s = v * 32768.0f;
                int32_t x = (int32_t)lrintf(s > 32767.0f ? 32767.0f : s < -32768.0f ? -32768.0f : s);
                put(f, (uint32_t)(uint16_t)(int16_t)x, 2);
            }
        }
    if (fclose(f) != 0)
        throw std::runtime_error("write failed: " + path);
}

} // namespace amyx_dsp
