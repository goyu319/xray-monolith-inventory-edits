#pragma once

namespace death_stumble
{
struct StumblePlant
{
    float time;
    u8 foot;
};

struct StumblePlantTrack
{
    const char* name;
    const StumblePlant* plants;
    unsigned count;
};

inline const StumblePlant* next_plant(const StumblePlantTrack* track,
    float clip_time, float clip_speed, float seconds_until_release)
{
    if (!track || clip_speed <= 0.f || seconds_until_release <= 0.f)
        return nullptr;
    constexpr float lookahead = .160f;
    const float ahead = seconds_until_release < lookahead ? seconds_until_release : lookahead;
    const float end = clip_time + ahead * clip_speed;
    for (unsigned i = 0; i < track->count; ++i)
    {
        const auto& plant = track->plants[i];
        if (plant.time >= clip_time && plant.time <= end)
            return &plant;
    }
    return nullptr;
}
}
