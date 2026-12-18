#pragma once

#include "DeathStumblePolicy.h"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace death_stumble
{
inline constexpr unsigned no_clip = (std::numeric_limits<unsigned>::max)();

struct ClipChoice
{
    unsigned index;
    unsigned weight;
};

struct ClipPair
{
    unsigned primary = no_clip;
    unsigned secondary = no_clip;
};

inline bool same_pair(ClipPair a, ClipPair b)
{
    return a.primary == b.primary && a.secondary == b.secondary;
}

namespace variety_detail
{
template <class Admit>
unsigned draw(const ClipChoice* clips, std::size_t count, std::uint32_t seed, Admit admitted)
{
    std::uint64_t total = 0;
    for (std::size_t i = 0; i < count; ++i)
        if (clips[i].index != no_clip && clips[i].weight && admitted(clips[i].index))
            total += clips[i].weight;
    if (!total)
        return no_clip;

    const std::uint64_t random = (std::uint64_t{mixed(seed)} << 32) | mixed(seed ^ 0xd392fa4bu);
    std::uint64_t cursor = random % total;
    for (std::size_t i = 0; i < count; ++i)
    {
        const ClipChoice& clip = clips[i];
        if (clip.index == no_clip || !clip.weight || !admitted(clip.index))
            continue;
        if (cursor < clip.weight)
            return clip.index;
        cursor -= clip.weight;
    }
    return no_clip;
}
}

inline unsigned choose_clip(const ClipChoice* clips, std::size_t count, std::uint32_t seed,
    unsigned previous = no_clip)
{
    const unsigned varied = variety_detail::draw(clips, count, seed ^ 0xcc127b13u,
        [previous](unsigned index) { return index != previous; });
    return varied != no_clip ? varied :
        variety_detail::draw(clips, count, seed ^ 0xcc127b13u, [](unsigned) { return true; });
}

inline float overlay_weight(std::uint32_t seed, float severity)
{
    severity = std::isfinite(severity) ? std::clamp(severity, 0.f, 1.f) : .5f;
    const unsigned chance = 62u + static_cast<unsigned>(18.f * severity);
    if (mixed(seed ^ 0xc27b5959u) % 100u >= chance)
        return 0.f;

    const float roll = float(mixed(seed ^ 0x4a3df035u) & 0xffffu) / 65535.f;
    return .20f + .10f * severity + .10f * roll;
}

// Entries contain only individually admissible motions. compatible(primary, secondary)
// certifies pairwise contact/pose admission. A missing secondary is a valid single clip.
template <class Compatible>
ClipPair choose_clip_pair(const ClipChoice* clips, std::size_t count, std::uint32_t seed,
    ClipPair previous, Compatible compatible)
{
    const auto secondary_for = [&](unsigned primary, unsigned exclude)
    {
        if (primary == no_clip)
            return no_clip;
        return variety_detail::draw(clips, count, seed ^ 0x136d9c17u,
            [&](unsigned index)
            {
                return index != primary && index != exclude && compatible(primary, index);
            });
    };

    const unsigned primary = variety_detail::draw(clips, count, seed ^ 0xcc127b13u,
        [](unsigned) { return true; });
    const ClipPair pair{primary, secondary_for(primary, no_clip)};
    if (!same_pair(pair, previous) || primary == no_clip)
        return pair;

    const unsigned secondary = secondary_for(primary, previous.secondary);
    if (secondary != no_clip)
        return {primary, secondary};

    const unsigned alternate = choose_clip(clips, count, seed, primary);
    if (alternate != no_clip && alternate != primary)
        return {alternate, secondary_for(alternate, no_clip)};
    return pair;
}
}
