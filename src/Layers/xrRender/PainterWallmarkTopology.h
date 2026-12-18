#pragma once
#include <cmath>

// Scratch is owned by the wallmark engine and used under its existing geometry lock.
class PainterWallmarkTopology
{
    static constexpr u32 empty = u32(-1);
    struct SourceVertex { u32 source, packed; };
    struct PendingEdge { u32 low, high, first; };
    xr_vector<u32> heads;
    xr_vector<u32> next;
    xr_vector<SourceVertex> sourceCache;
    xr_vector<PendingEdge> pending;
    u32 mask = 0;
    bool degenerate = false;

    static u32 bucket(int x, int y, int z)
    {
        return u32(x) * 73856093u ^ u32(y) * 19349663u ^ u32(z) * 83492791u;
    }

    static int cell(double x) { return static_cast<int>(std::floor(x * 8.0)); }

    u32 pack(CDB::Collector& mesh, const Fvector* vertices, u32 source)
    {
        auto& cache = sourceCache[source & mask];
        if (cache.source == source)
            return cache.packed;

        const Fvector& p = vertices[source];
        u32 id = empty;
        // Level extents outside this range and non-finite positions use the original search.
        if (std::abs(p.x) < 1e8f && std::abs(p.y) < 1e8f && std::abs(p.z) < 1e8f)
        {
            const int x0 = cell(double(p.x) - EPS), x1 = cell(double(p.x) + EPS);
            const int y0 = cell(double(p.y) - EPS), y1 = cell(double(p.y) + EPS);
            const int z0 = cell(double(p.z) - EPS), z1 = cell(double(p.z) + EPS);
            // Several accepted vertices can be within the weld tolerance. Keep the first
            // in creation order, exactly as the collector's linear search does.
            for (int x = x0; x <= x1; ++x)
                for (int y = y0; y <= y1; ++y)
                    for (int z = z0; z <= z1; ++z)
                        for (u32 i = heads[bucket(x,y,z) & mask]; i != empty; i = next[i])
                            if (i < id && mesh.verts[i].similar(p, EPS))
                                id = i;
            if (id == empty)
            {
                id = u32(mesh.verts.size());
                mesh.verts.push_back(p);
                auto& head = heads[bucket(cell(p.x),cell(p.y),cell(p.z)) & mask];
                next.push_back(head);
                head = id;
            }
        }
        else
        {
            id = mesh.VPack(p, EPS);
            if (next.size() < mesh.verts.size())
                next.push_back(empty);
            return id;
        }
        cache = {source, id};
        return id;
    }

public:
    void begin(u32 count)
    {
        u32 slots = 1;
        while (slots < count * 2u) slots *= 2;
        mask = slots - 1;
        heads.assign(slots, empty);
        sourceCache.assign(slots, SourceVertex{empty,0});
        next.clear();
        next.reserve(count * 3u);
        degenerate = false;
    }

    void add(CDB::Collector& mesh, const Fvector* vertices, const CDB::TRI& source)
    {
        CDB::TRI face;
        for (u32 i = 0; i < 3; ++i)
            face.verts[i] = pack(mesh, vertices, source.verts[i]);
        face.dummy = 0;
        degenerate |= face.verts[0] == face.verts[1] || face.verts[1] == face.verts[2] || face.verts[2] == face.verts[0];
        mesh.faces.push_back(face);
    }

    void connect(CDB::Collector& mesh, xr_vector<u32>& adjacency)
    {
        // Edges repeated in the same face compare equal under the original sort.
        // Its tie order is library-specific. Keep its exact result for this case.
        if (degenerate) { mesh.calc_adjacency(adjacency); return; }
        const u32 count = u32(mesh.faces.size()) * 3u;
        u32 slots = 1;
        while (slots < count * 2u) slots *= 2;
        pending.assign(slots, PendingEdge{empty,0,empty});
        adjacency.assign(count, empty);
        for (u32 i = 0; i < count; ++i)
        {
            const u32 face = i / 3u, side = i % 3u;
            const auto& vertices = mesh.faces[face].verts;
            u32 a = vertices[side], b = vertices[(side + 1u) % 3u];
            if (b < a) std::swap(a,b);
            u32 k = (a * 2654435761u ^ b * 2246822519u) & (slots - 1u);
            while (pending[k].low != empty && (pending[k].low != a || pending[k].high != b))
                k = (k + 1u) & (slots - 1u);
            auto& edge = pending[k];
            if (edge.low == empty) edge = {a,b,i};
            else if (edge.first == empty) edge.first = i;
            else
            {
                // The original sort pairs adjacent face IDs two at a time on a non-manifold edge.
                adjacency[i] = edge.first / 3u;
                adjacency[edge.first] = face;
                edge.first = empty;
            }
        }
    }
};
