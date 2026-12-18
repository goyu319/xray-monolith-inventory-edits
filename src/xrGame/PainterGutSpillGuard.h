#pragma once

#include <algorithm>
#include <cmath>

namespace painter_gut_spill::motion
{
constexpr unsigned max_links = 32;
constexpr unsigned no_parent = max_links;

struct Link
{
    unsigned parent = no_parent;
    float rest = 0.f;
};

struct Sample
{
    Fvector position;
    Fvector linear;
    Fvector spin;
    float orientation[4];
};

enum class Fault { None, NonFinite, OutsideLevel, LinkStretch, LinkSpeed, LinkSpin, RopeSpan, HostDistance };

inline bool finite(const Fvector& v)
{
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

inline bool valid_orientation(const Sample& s)
{
    float norm = 0.f;
    for (const float v : s.orientation)
        norm += v * v;
    return std::isfinite(norm) && norm >= .25f && norm <= 4.f;
}

inline bool valid_pose(const Sample& s)
{
    return finite(s.position) && valid_orientation(s);
}

inline bool in_level(const Fvector& p, const Fbox& bounds)
{
    constexpr float margin = 3.f;
    return finite(p) &&
        p.x >= bounds.min.x - margin && p.x <= bounds.max.x + margin &&
        p.y >= bounds.min.y - margin && p.y <= bounds.max.y + margin &&
        p.z >= bounds.min.z - margin && p.z <= bounds.max.z + margin;
}

inline Fvector center(const Sample* samples, unsigned count)
{
    Fvector center;
    center.set(0.f, 0.f, 0.f);
    for (unsigned i = 0; i < count; ++i)
        center.add(samples[i].position);
    return center.mul(1.f / count);
}

inline Fault fault(const Link* links, const Sample* samples, unsigned count, float length,
    const Fbox& bounds, const Fvector* host, bool attached)
{
    for (unsigned i = 0; i < count; ++i)
    {
        const Sample& s = samples[i];
        if (!valid_pose(s) || !finite(s.linear) || !finite(s.spin))
            return Fault::NonFinite;
        if (!in_level(s.position, bounds))
            return Fault::OutsideLevel;
    }
    const Fvector middle = center(samples, count);
    const float span = std::max(1.25f, 1.25f * length);
    const float host_span = attached ? std::max(2.75f, 2.f * length + .5f) : 15.f;
    for (unsigned i = 0; i < count; ++i)
    {
        const Sample& s = samples[i];
        const Link& link = links[i];
        if (link.parent != no_parent)
        {
            const Sample& parent = samples[link.parent];
            const float limit = std::max(.24f, 3.f * link.rest);
            if (s.position.distance_to_sqr(parent.position) > limit * limit)
                return Fault::LinkStretch;
            if (s.linear.distance_to_sqr(parent.linear) > 24.f * 24.f)
                return Fault::LinkSpeed;
        }
        // The normal ODE limit for these links is 40 rad/s. Allow ordinary
        // clamped spin and catch overshoot as well as strong linear fling.
        if (s.linear.square_magnitude() > 60.f * 60.f)
            return Fault::LinkSpeed;
        if (s.spin.square_magnitude() > 45.f * 45.f)
            return Fault::LinkSpin;
        if (s.position.distance_to_sqr(middle) > span * span)
            return Fault::RopeSpan;
        if (host && s.position.distance_to_sqr(*host) > host_span * host_span)
            return Fault::HostDistance;
    }
    return Fault::None;
}
}
