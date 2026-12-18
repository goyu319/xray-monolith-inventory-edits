#pragma once

#include <algorithm>
#include <cstdint>

namespace death_stumble
{
enum class Family { running, lateral, standing, crouched };
enum class Route { existing, free_shell, hybrid };
enum class Release { keep_playing, chosen_window, deadline, contact, unsupported, ownership_changed };
inline constexpr unsigned max_active_hybrids = 3;

struct Context
{
    Family family;
    bool enabled;
    bool confirmed_death;
    bool ownership_available;
    bool compatible_motion;
    bool unsafe_entry;
    unsigned active_hybrids;
    unsigned clip_first_safe_ms;
    unsigned clip_last_safe_ms;
};

struct Plan
{
    Route route;
    unsigned first_safe_ms = 0;
    unsigned selected_ms = 0;
    unsigned deadline_ms = 0;
};

struct Frame
{
    unsigned elapsed_ms;
    bool committed_pose;
    bool blocking_contact;
    bool support_lost;
    bool ownership_changed;
};

struct Profile
{
    unsigned chance_percent;
    unsigned first_ms;
    unsigned last_ms;
};

inline Profile profile(Family family)
{
    switch (family)
    {
    case Family::running: return {86, 160, 640};
    case Family::lateral: return {72, 95, 470};
    case Family::standing: return {76, 105, 430};
    case Family::crouched: return {55, 85, 310};
    }
    return {0, 0, 0};
}

// Mix each independently chosen part of the plan without touching animation or AI RNG state.
inline uint32_t mixed(uint32_t value)
{
    value ^= value >> 16;
    value *= 0x7feb352du;
    value ^= value >> 15;
    value *= 0x846ca68bu;
    return value ^ (value >> 16);
}

inline Plan choose(const Context& ctx, uint32_t death_seed)
{
    if (!ctx.enabled || !ctx.confirmed_death || !ctx.ownership_available)
        return {Route::existing};
    if (ctx.unsafe_entry || ctx.active_hybrids >= max_active_hybrids)
        return {Route::free_shell};
    if (!ctx.compatible_motion)
        return {Route::existing};

    const Profile settings = profile(ctx.family);
    const unsigned lower = std::max(settings.first_ms, ctx.clip_first_safe_ms);
    const unsigned upper = std::min(settings.last_ms, ctx.clip_last_safe_ms);
    if (lower >= upper || mixed(death_seed ^ 0xa2c63d91u) % 100 >= settings.chance_percent)
        return {Route::free_shell};

    const unsigned span = upper - lower;
    const unsigned third = span / 3;
    const unsigned roll = mixed(death_seed ^ 0x5036be4fu) % 100;
    const unsigned start = roll < 22 ? lower : roll < 80 ? lower + third : lower + 2 * third;
    const unsigned end = roll < 22 ? lower + third : roll < 80 ? lower + 2 * third : upper;
    const unsigned selected = start + mixed(death_seed ^ 0xdf72814bu) % (end - start + 1);
    return {Route::hybrid, lower, selected, upper};
}

inline Release release_for(const Plan& plan, const Frame& frame)
{
    if (plan.route != Route::hybrid)
        return Release::keep_playing;
    if (frame.ownership_changed)
        return Release::ownership_changed;
    if (frame.blocking_contact)
        return Release::contact;
    if (frame.support_lost)
        return Release::unsupported;
    if (frame.elapsed_ms >= plan.deadline_ms)
        return Release::deadline;
    if (frame.committed_pose && frame.elapsed_ms >= plan.selected_ms)
        return Release::chosen_window;
    return Release::keep_playing;
}
}
