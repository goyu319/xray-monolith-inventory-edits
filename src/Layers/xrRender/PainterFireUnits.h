#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include "PainterFireSpread.h"
#include "PainterFireFamilies.h"

namespace PainterFireUnits
{
namespace PFS = PainterFireSpread;
namespace PFF = PainterFireFamilies;

inline uint32_t mix(uint32_t key)
{
    key ^= key >> 16;
    key *= 0x7feb352du;
    key ^= key >> 15;
    key *= 0x846ca68bu;
    return key ^ (key >> 16);
}
inline float unit01(uint32_t h) { return float(h >> 8) * (1.f / 16777216.f); }
inline uint32_t fold(uint64_t key) { return mix(uint32_t(key) ^ mix(uint32_t(key >> 32) + 0x9e3779b9u)); }

// the unit of a spreading fire's cell, of one family
inline uint64_t cellKey(uint32_t lineage, PFF::Family family) { return (uint64_t(lineage) << 8) | uint64_t(family); }
// the unit of a fire that has no cell (a crown, a trunk, a bottle's pool and its flames, a body)
inline uint64_t ownKey(uint64_t group, PFF::Family family) { return (uint64_t(1) << 63) | (group << 8) | uint64_t(family); }

// which of the four baked variants a unit plays (the same for every flame of the unit)
inline unsigned variant(uint64_t key) { return fold(key) & 3u; }
// how fast it plays its takes: every unit at its own speed, every flame of it at the same speed
inline float rate(uint64_t key) { return .90f + .22f * unit01(mix(fold(key) * 2654435761u + 17u)); }
// where in its loop the unit starts (frames)
inline float phase(uint64_t key, float frames) { return unit01(mix(fold(key) + 0x51ed27u)) * frames; }
// The flames of one unit play its clock with a small, smooth offset of their own (frames): neighbours differ by a few
// frames, so copies of one take never repeat side by side, and no straight line through the fire plays in step.
inline float spatialPhase(float x, float z)
{
    return 7.f * std::sin(.61f * x + .27f * z) + 6.f * std::sin(-.33f * x + .74f * z + 1.3f) +
           4.f * std::sin(1.13f * x + .89f * z + 2.1f);
}
inline float loopFrame(float seconds, float fps, float speed, float start, float frames)
{
    if (!(frames >= 1.f)) return 0.f;
    float f = std::fmod(seconds * fps * speed + start, frames);
    if (f < 0.f) f += frames;
    return f;
}

// ------------------------------------------------------------------------------------------------ stages
// catch -> grow -> full -> die down -> embers: always forward, never back (no swap in the middle of a burn)
enum class Stage : uint8_t { Catch = 0, Grow = 1, Full = 2, Die = 3, Embers = 4 };
inline const char* stageName(Stage s)
{
    static const char* names[] = {"catch", "grow", "full", "die", "embers"};
    return names[unsigned(s) < 5u ? unsigned(s) : 2u];
}
// The grow window of a cell's picture (firerework: 1.5 s + 0.45 of its fuel's catch time).
inline float growTime(PFS::Fuel fuel) { return 1.5f + .45f * PFS::rule(fuel).catchTime; }
// A spreading fire's cell: its state, seconds in that state, seconds since its picture caught.
inline Stage cellStage(PFS::State state, float t, PFS::Fuel fuel, float sinceCaught, bool embersAfter)
{
    switch (state)
    {
    case PFS::CATCHING: return Stage::Catch;
    case PFS::BURNING: return sinceCaught < growTime(fuel) ? Stage::Grow : Stage::Full;
    case PFS::DYING:
    {
        const float k = t / std::max(.1f, PFS::rule(fuel).dieTime);
        return embersAfter && k >= .55f ? Stage::Embers : Stage::Die;
    }
    case PFS::BURNT: return embersAfter ? Stage::Embers : Stage::Die;
    default: return Stage::Catch;
    }
}
// A fire with its own lifetime (a crown, a trunk, a pool, a body): growFor seconds of growth, its last dieFor seconds die.
inline Stage timedStage(float age, float life, float growFor, float dieFor, bool embersAfter)
{
    if (age < std::min(.6f, .3f * growFor)) return Stage::Catch;
    if (age < growFor) return Stage::Grow;
    if (life > 0.f && age >= life - dieFor)
    {
        const float k = (age - (life - dieFor)) / std::max(.1f, dieFor);
        return embersAfter && k >= .55f ? Stage::Embers : Stage::Die;
    }
    return Stage::Full;
}
inline Stage later(Stage a, Stage b) { return unsigned(a) >= unsigned(b) ? a : b; }

// ------------------------------------------------------------------------------------------------ moods
// The situation picks the unit's mood; it holds at least holdFor seconds and needs a clear change to move (no flicker
// between two takes when the wind or the rain sits at a threshold).
struct MoodState
{
    PFF::Mood mood = PFF::Calm;
    float since = -1.e9f;
    bool gust = false, rain = false, started = false;
};
constexpr float moodHold = 4.f;
inline PFF::Mood steadyMood(MoodState& m, PFF::Family family, bool roofed, float rain, float wind, float now, uint32_t salt)
{
    if (!roofed && family != PFF::Room)
    {
        if (m.rain ? rain < .18f : rain >= .28f) m.rain = !m.rain;
    }
    else m.rain = false;
    if (!roofed)
    {
        if (m.gust ? wind < 2.0f : wind >= 2.8f) m.gust = !m.gust;
    }
    else m.gust = false;
    const uint32_t style = mix(salt) % 8u;
    const PFF::Mood resting = style == 0 ? PFF::Split : style == 1 ? PFF::Twist : PFF::Calm;
    const PFF::Mood want = m.rain ? PFF::Rain : m.gust ? PFF::Gust : resting;
    if (!m.started)
    {
        m.started = true;
        m.mood = want;
        m.since = now;
    }
    else if (want != m.mood && now - m.since >= moodHold)
    {
        m.mood = want;
        m.since = now;
    }
    return m.mood;
}

// ------------------------------------------------------------------------------------------------ ground fronts
// The ground under a grass front, from the measured heights of the cell and its neighbours (the level's own ground):
// y = y0 + slopeX (x - x0) + slopeZ (z - z0). Weighted least squares; false when the points do not fit one plane.
struct Plane
{
    float slopeX = 0.f, slopeZ = 0.f, rms = 0.f;
};
inline bool fitPlane(const float* xs, const float* ys, const float* zs, unsigned n, float x0, float y0, float z0, Plane& out)
{
    out = Plane{};
    if (n < 2) return false;
    double sxx = 0., sxz = 0., szz = 0., sxy = 0., szy = 0.;
    for (unsigned i = 0; i < n; ++i)
    {
        const double dx = xs[i] - x0, dz = zs[i] - z0, dy = ys[i] - y0;
        sxx += dx * dx; sxz += dx * dz; szz += dz * dz; sxy += dx * dy; szy += dz * dy;
    }
    const double det = sxx * szz - sxz * sxz;
    if (!(std::fabs(det) > 1.e-6))
    {
        // all on one line: the slope along it only (the lattice's neighbours lie along its axes)
        if (sxx + szz <= 1.e-6) return false;
        if (sxx >= szz) out.slopeX = float(sxy / sxx);
        else out.slopeZ = float(szy / szz);
    }
    else
    {
        out.slopeX = float((sxy * szz - szy * sxz) / det);
        out.slopeZ = float((szy * sxx - sxy * sxz) / det);
    }
    double e = 0.;
    for (unsigned i = 0; i < n; ++i)
    {
        const double r = (ys[i] - y0) - out.slopeX * (xs[i] - x0) - out.slopeZ * (zs[i] - z0);
        e += r * r;
    }
    out.rms = float(std::sqrt(e / double(n)));
    // never steeper than 40 degrees (a step or a wall is no slope a front lies on)
    const float steep = std::sqrt(out.slopeX * out.slopeX + out.slopeZ * out.slopeZ);
    if (!(steep <= .84f) || !(out.rms <= .22f)) { out = Plane{}; return false; }
    return true;
}
// The size of a grass front's flame (the family take times this): every cell carries one, wide enough to overlap its
// neighbours into one front; a crowded, tall fire draws fewer and bigger ones (every second cell).
inline float grassScale(float size, bool big)
{
    const float s = std::min(1.f, std::max(0.f, size));
    return big ? std::min(.75f + .75f * s, 1.6f) * 1.25f : .62f + .55f * s;
}

// ------------------------------------------------------------------------------------------------ fitted volumes
// A take placed on what burns: its box scaled (sx, sy, sz) from the baked size, standing with its foot at (x, y, z).
struct Fit
{
    float sx = 1.f, sy = 1.f, sz = 1.f;
    float x = 0.f, y = 0.f, z = 0.f;
    bool valid = false;
};
// What the family takes were baked around (firefam.py): the fuel's width, height and height of its bottom over the floor
// of the take's box.
struct Baked
{
    float width, height, base;
};
inline Baked bakedFuel(PFF::Family f)
{
    switch (f)
    {
    case PFF::Crown: return {4.2f, 5.0f, 1.6f};   // a crown 5 m tall, 4 m across, 1.6 m over the floor
    case PFF::Bush: return {1.7f, 1.45f, 0.f};    // a bush 1.7 m across, 1.45 m tall, on the ground
    case PFF::Trunk: return {.40f, 2.6f, 0.f};    // a trunk 0.4 m thick, its bark burning 2.6 m up
    case PFF::Cloth: return {.60f, 1.8f, 0.f};    // a standing person
    default: return {1.f, 1.f, 0.f};
    }
}
// A crown or a bush: ONE fire for the whole leafed crown, the take scaled to it (the crown's leaves stand where the baked
// crown stood; its flames rise out of and over it). lo / hi: the crown's leaf bounds.
inline Fit fitCanopy(PFF::Family family, const float lo[3], const float hi[3])
{
    Fit out;
    const Baked b = bakedFuel(family);
    const float W = hi[0] - lo[0], H = hi[1] - lo[1], D = hi[2] - lo[2];
    if (!(W > .2f && H > .2f && D > .2f)) return out;
    // (the take keeps near its baked proportions and size: stretched far, its voxels show as coarse scales - a big crown
    // gets a big fire, not a blown-up one)
    const bool crown = family == PFF::Crown;
    const float sh = std::clamp(.5f * (W + D) / b.width, crown ? .55f : .5f, crown ? 1.5f : 1.6f);
    float sv = std::clamp(H / b.height, .85f * sh, 1.25f * sh);
    sv = std::clamp(sv, .5f, crown ? 1.9f : 1.6f);
    out.sx = out.sz = sh;
    out.sy = sv;
    out.x = .5f * (lo[0] + hi[0]);
    out.z = .5f * (lo[2] + hi[2]);
    out.y = lo[1] - b.base * sv;
    out.valid = true;
    return out;
}
constexpr unsigned trunkPieces = 3;
constexpr float trunkPieceStep = 3.3f;
// how many pieces a trunk burning from footY up to burningTop shows
inline unsigned trunkPieceCount(float footY, float burningTop)
{
    const float climbed = burningTop - footY;
    unsigned n = 1;
    while (n < trunkPieces && climbed > float(n) * trunkPieceStep + .6f) ++n;
    return n;
}
// piece k (0 = the one on the ground) of a trunk burning from footY up to burningTop
inline Fit fitTrunk(float axisX, float axisZ, float footY, float radius, float burningTop, unsigned piece = 0)
{
    Fit out;
    const Baked b = bakedFuel(PFF::Trunk);
    out.sx = out.sz = std::clamp(2.f * radius / b.width, .8f, 2.2f);
    const float base = footY + float(piece) * trunkPieceStep;
    const float climbed = std::clamp(burningTop - base, 0.f, trunkPieceStep + 1.f);
    out.sy = std::clamp((climbed + 2.8f) / 5.4f, .55f, 1.35f);
    out.x = axisX;
    out.z = axisZ;
    out.y = base;
    out.valid = true;
    return out;
}
// A burning person: the cloth take's box around the posed body (width, height, depth of its bones) - the baked shell
// holds the flame about 40 % of the box's depth at coat height.
struct Extent
{
    float width, height, depth;
};
inline Extent clothExtent(float width, float height, float depth, bool low, float meshDepth = 0.f)
{
    const float side = low ? .26f : .35f;
    return {std::max(.25f, width + side), height + std::min(low ? .48f : .88f, .32f + .36f * height),
            low ? std::max(.25f, depth + .26f) : std::max(depth + .22f, std::clamp(meshDepth / .40f, .65f, 1.6f))};
}
inline float clothForward(float coatDepth) { return std::min(.07f, .088f * coatDepth); }
// The cloth take's scales on a body: it was baked round a standing person 1.8 m tall, so a standing body gets it at its own
// height (the approved look, flames from the legs to the chest and over the shoulders), never narrower than the bones'
// spread or the coat's depth; a body that lies gets the low extent above.
inline Extent clothScales(float width, float height, float depth, bool low, float meshDepth, float meshHeight)
{
    if (low)
    {
        const Extent e = clothExtent(width, height, depth, true, meshDepth);
        return {e.width / 1.6f, e.height / 3.2f, e.depth / 1.6f};
    }
    const float s = std::clamp(std::max(height, meshHeight) / 1.8f, .7f, 1.3f);
    return {std::max(s, (width + .35f) / 1.6f), s, std::max(s, (meshDepth + .9f) / 1.6f)};
}

// ------------------------------------------------------------------------------------------------ steps
// Steps through the flames of one fire: the nearer and bigger on the screen the more (up to the ceiling 96 x detail), held
// to what all the fires cost together - and never under the player's floor (painter_fire_min_steps), however many burn.
// qk: the detail setting times the crowd factor; onScreen: box height / distance; cover: its share of the screen; share:
// what the crowd leaves each fire (1: no sharing).
inline float fireSteps(float qk, float onScreen, float cover, float share, float minSteps)
{
    const float want = std::clamp((16.f + 90.f * onScreen) * qk, 10.f, std::max(10.f, 96.f * qk));
    const float least = std::min(share < 1.f ? 6.f : 10.f, want);
    float steps = std::floor(std::clamp(24.f * qk * share / std::max(cover, .01f), least, want));
    if (minSteps > 0.f) steps = std::max(steps, std::floor(std::min(minSteps, 96.f)));
    return steps;
}
// The ray-start dither's rotation for this frame (0..1): a Weyl sequence, every frame a new offset, evenly spread - the
// temporal upscaler averages the grain out instead of keeping one fixed pattern.
inline float framePhase(uint32_t frame) { return float((frame * 2654435769u) >> 8) * (1.f / 16777216.f); }

// What a fire draws in a frame: its exact take when that is on the graphics card; while it loads, the full take it already
// draws when that is the same family's loop (no extra swap); else its family's half-detail stand-in; else - only while even
// that loads, at a level's start - nothing of its family (take -1: the legacy picture it always had).
struct Choice
{
    int take = -1;
    bool compact = false;
};
inline Choice chooseDrawn(int target, bool targetResident, bool flaring, int active, bool activeCompact, bool activeResidentLoop,
                          bool activeSameFamily, int stand, bool standReady)
{
    if (target >= 0 && targetResident) return {target, false};
    if (!flaring && active >= 0 && !activeCompact && activeResidentLoop && activeSameFamily) return {active, false};
    if (stand >= 0 && standReady) return {stand, true};
    return {};
}
// A loop that plays holds a moment before it changes (no flicker between takes as the situation wobbles); a first picture, a
// stand-in or legacy picture being replaced, a flare, a flare's end or a change of family (a stage: grass to embers) go at once.
inline bool changeDue(bool shown, bool loopPlaying, bool flaring, uint32_t msSinceChange, bool familyChanges)
{
    return !shown || !loopPlaying || flaring || msSinceChange >= 1200u || familyChanges;
}
// A fitted volume keeps its look at its size: a metre of it does what a metre of the baked take did, times 1 / this.
inline float fitDensityScale(float sx, float sy, float sz) { return std::cbrt(std::max(1.e-3f, sx * sy * sz)); }

// A fire that matters for loading: near, and in front of the camera (or right beside it). A resident take is kept a little
// farther out than a new one is asked for (no churn at the edge).
inline bool inView(float distance2, float forward, bool resident)
{
    const float radius = resident ? 142.f : 118.f;
    return distance2 <= radius * radius && (distance2 < 36.f || (forward > .10f && forward * forward >= .19f * distance2));
}

// ------------------------------------------------------------------------------------------------ light
// The release's (2505) lamp strength from a take's light curve: energy -> strength.
inline float lampStrength(float energy, float fade, float lightK, float scale)
{
    return std::min(std::sqrt(std::max(energy, 0.f) / 2.4f), 5.f) * fade * lightK * scale;
}
// Ease toward a target (time constant tau seconds): lamps never jump.
inline float ease(float value, float target, float dt, float tau)
{
    const float k = 1.f - std::exp(-std::max(0.f, dt) / std::max(.001f, tau));
    return value + (target - value) * k;
}
} // namespace PainterFireUnits
