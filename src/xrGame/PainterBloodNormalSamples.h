#pragma once

// Both offsets, receiver checks and their order match the geometry-ray script.
// Float vector fields are rounded at the same assignments as the script binding.
namespace painter_blood_normal
{
#pragma float_control(precise, on, push)
inline void sample_origins(const Fvector& origin, const Fvector& direction, Fvector& up, Fvector& right)
{
    const double x = direction.x, y = direction.y, z = direction.z;
    if (fabs(fabs(y) - 1.0) < 0.00001)
    {
        const double scale = 1.0 / sqrt(x * x + y * y);
        right.set(float(-y * scale), float(x * scale), 0.f);
        up.set(float(-z * right.y), float(z * right.x), float(x * right.y - y * right.x));
    }
    else
    {
        const double scale = 1.0 / sqrt(x * x + z * z);
        right.set(float(z * scale), 0.f, float(-x * scale));
        up.set(float(y * right.z), float(z * right.x - x * right.z), float(-y * right.x));
    }
    up.mul(0.01f).add(origin);
    right.mul(0.01f).add(origin);
}
#pragma float_control(pop)

enum SampleKind { miss = 1, world = 2, model = 3 };
constexpr int both_matched = 16;

inline bool sample(CRayPick& ray, const Fvector& origin, const Fvector& direction,
                   const CScriptGameObject* expected, Fvector& point, SampleKind& kind)
{
    ray.start_position = origin;
    ray.direction = direction;
    if (!ray.query())
    {
        kind = miss;
        return false;
    }
    CScriptGameObject* actual = ray.get_object();
    kind = actual ? model : world;
    if (actual != expected && (!actual || !expected || actual->ID() != expected->ID()))
        return false;
    point.set(direction).mul(ray.get_distance()).add(origin);
    return true;
}

inline int query(CRayPick& ray, const Fvector& origin, const Fvector& direction,
                  CScriptGameObject* expected, Fvector& first, Fvector& second)
{
    Fvector up, right;
    sample_origins(origin, direction, up, right);
    SampleKind a, b;
    if (!sample(ray, up, direction, expected, first, a))
        return a;
    const bool accepted = sample(ray, right, direction, expected, second, b);
    return a + 4 * b + (accepted ? both_matched : 0);
}
}
