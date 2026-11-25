// What every part of the mod shares: the loader's host table and the mod's handle, the log.
#pragma once
#include <array>
#include <string>
#include <vector>
#include "mml/mml.h"

namespace mod {
extern const MmlHost *H;
extern MmlMod *M;

inline MmlFrameInfo FrameInfo(void *frame) {
    MmlFrameInfo info{sizeof(MmlFrameInfo)};
    H->frame_info(M, frame, &info);
    return info;
}
struct FrameMatrix {
    std::array<float,16> values{};
    bool available = false;
    const float *data() const { return values.data(); }
    float operator[](size_t i) const { return values[i]; }
    explicit operator bool() const { return available; }
};
inline FrameMatrix WorldFrame(void *frame) {
    FrameMatrix result;
    result.available = H->frame_world(M, frame, result.values.data()) != 0;
    return result;
}
inline std::vector<void *> FrameChildren(void *frame, bool descendants = false) {
    const int count = H->frame_children(M, frame, descendants, nullptr, 0);
    if (count <= 0) return {};
    std::vector<void *> result(count);
    const int actual = H->frame_children(M, frame, descendants, result.data(), count);
    if (actual < count) result.resize(actual > 0 ? actual : 0);
    return result;
}
void Log(const char *fmt, ...);
void Warn(const char *fmt, ...);
void Reply(MmlReply *r, const std::string &text);
} // namespace mod
