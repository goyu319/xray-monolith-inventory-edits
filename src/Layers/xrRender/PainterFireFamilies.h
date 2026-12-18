#pragma once

#include <algorithm>
#include <cstdint>

namespace PainterFireFamilies
{
enum Family : uint8_t { None, Grass, Bush, Trunk, Crown, Wall, Logs, Room, Cloth, Fuel, Ember, FamilyCount };
enum Mood : uint8_t { Calm, Flare, Gust, Split, Twist, Sputter, Rain, MoodCount };

struct Inputs
{
    bool roofed, dying;
    float rain, wind, remaining;
};

inline uint32_t mix(uint32_t key)
{
    key ^= key >> 16;
    key *= 0x7feb352du;
    key ^= key >> 15;
    key *= 0x846ca68bu;
    return key ^ (key >> 16);
}

inline Mood loopMood(Family family, const Inputs& input, uint32_t salt)
{
    if (!input.roofed && family != Room && input.rain >= .24f) return Rain;
    if (input.dying || input.remaining < .16f) return Sputter;
    if (!input.roofed && input.wind >= 2.5f) return Gust;
    const uint32_t style = mix(salt) % 8u;
    return style == 0 ? Split : style == 1 ? Twist : Calm;
}

inline uint32_t groundVariant(int x, int z)
{
    return (uint32_t(x) & 1u) | ((uint32_t(z) & 1u) << 1u);
}

inline uint32_t wallVariant(int along, int height)
{
    return groundVariant(along, height);
}

// Retain the world-space contact and fit both sides in the qualified envelope.
inline float fitAxis(float envelope, float oldFoot, float newFoot, float desired)
{
    if (envelope <= 0.f || desired <= 0.f ||
        oldFoot < 0.f || oldFoot > 1.f || newFoot < 0.f || newFoot > 1.f) return 0.f;
    float result = std::min(envelope, desired);
    if (newFoot > .00001f) result = std::min(result, envelope * oldFoot / newFoot);
    if (newFoot < .99999f) result = std::min(result, envelope * (1.f - oldFoot) / (1.f - newFoot));
    return result;
}

inline float fade(float seconds, float duration)
{
    const float f = std::max(0.f, std::min(1.f, seconds / duration));
    return f * f * (3.f - 2.f * f);
}
}
