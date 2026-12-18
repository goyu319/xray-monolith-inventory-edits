#pragma once
#include <cstring>

// Only an explicit static receiver query can populate this snapshot.
// A different draw ray or a new frame falls back to the ordinary world pick.
struct PainterStaticWallmarkHit
{
    const void* triangles;
    const void* vertices;
    u64 worldCookie;
    u32 frame;
    Fvector origin;
    Fvector direction;
    float range;
    int element;
    float distance;

    static PainterStaticWallmarkHit& last()
    {
        static thread_local PainterStaticWallmarkHit hit{};
        return hit;
    }

    bool matches(const void* currentTriangles, const void* currentVertices, u64 currentWorldCookie,
        u32 currentFrame, const Fvector& start, const Fvector& dir, float limit) const
    {
        return triangles && triangles == currentTriangles && vertices == currentVertices && worldCookie == currentWorldCookie
            && frame == currentFrame && std::memcmp(&range, &limit, sizeof(float)) == 0
            && std::memcmp(&origin.x, &start.x, 3 * sizeof(float)) == 0
            && std::memcmp(&direction.x, &dir.x, 3 * sizeof(float)) == 0;
    }
};
