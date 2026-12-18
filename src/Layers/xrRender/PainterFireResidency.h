#pragma once
// Painter fire: which optional fire atlases are on the graphics card (pure rules, no engine types - the offline loading replay
// runs the same code). The release's lesson (the owner's 2701 test log: 8,817 reads, 63 uploads, 8,754 budget deferrals): a
// read starts only when its atlas fits, an atlas that a visible fire draws stays, and the most important demand gets the room;
// a preload (what a fire draws next) only takes free room or an unused atlas.
// Every family also has a small resident stand-in (its calm take at half detail, read after the legacy takes, outside this
// budget), so a fire draws its own family's shape from its first frame while its exact take loads.
#include <algorithm>
#include <cstdint>
#include <vector>

namespace PainterFireResidency
{
enum State : int8_t { Invalid = -1, Absent = 0, Reading = 1, Resident = 2 };
struct Slot
{
    uint64_t bytes = 0;            // logical graphics-card bytes once resident
    State state = Absent;
    uint32_t demandFrame = 0;      // last frame a fire asked for it (frames count from 1)
    uint32_t demandSince = 0;      // first frame of the current run of asks
    unsigned demandPriority = 0;   // how much the asking fires matter (their size on the screen)
    bool demandWant = false;       // a fire asked for it as what it draws now (not only as a preload of what comes next)
    uint32_t useFrame = 0;         // last frame a draw used it
    unsigned usePriority = 0;      // how much those draws mattered
    uint32_t readyAt = 0;          // ms: when it became resident
    uint32_t retryAfter = 0;       // ms: an evicted or failed atlas is not asked for again before then
    bool blocked = false;          // counted once per blocked run
};
struct Stats
{
    uint32_t admitted = 0, evicted = 0, blocked = 0, stale = 0, uploaded = 0, failed = 0, tooBig = 0;
};
struct Decision
{
    int read = -1;   // start reading this slot (its bytes are reserved)
    int evict = -1;  // retire this resident slot first (nothing is read in this frame)
};
class Policy
{
public:
    uint64_t budget = 96ull << 20, used = 0, reserved = 0, peak = 0;
    uint32_t frame = 1;
    unsigned residentCount = 0, peakCount = 0;
    Stats stats;
    static constexpr uint32_t holdMs = 1500u;   // a fresh atlas stays at least this long (no churn)
    static constexpr uint32_t retryMs = 750u;

    void beginFrame() { ++frame; }
    bool current(const Slot& s) const { return s.demandFrame && frame - s.demandFrame <= 2u; }
    bool inUse(const Slot& s) const { return s.useFrame && frame - s.useFrame <= 2u; }
    // a fire wants this atlas (it is not resident yet, or should stay); true when it can be drawn now. A preload (the next
    // stage's take, a flare) is read only into free room or in place of an atlas nobody draws or asks for: it never pushes
    // out an atlas another fire draws (no fire's loading takes another fire's picture away - nor back again)
    bool demand(Slot& s, unsigned priority, bool preload = false)
    {
        if (s.state == Invalid) return false;
        if (s.demandFrame != frame)
        {
            if (!s.demandFrame || frame - s.demandFrame > 2u) s.demandSince = frame;
            s.demandFrame = frame;
            s.demandPriority = priority;
            s.demandWant = !preload;
        }
        else
        {
            s.demandPriority = std::max(s.demandPriority, priority);
            s.demandWant = s.demandWant || !preload;
        }
        return s.state == Resident;
    }
    // a draw used this resident atlas in this frame: it is not retired while it is in use by a fire that matters as much
    void use(Slot& s, unsigned priority)
    {
        if (s.state != Resident) return;
        if (s.useFrame != frame) { s.useFrame = frame; s.usePriority = priority; }
        else s.usePriority = std::max(s.usePriority, priority);
    }
    // one decision a frame (one read in flight at a time); slots: any vector of Slot* (the engine's has its own allocator)
    template <class Slots> Decision admit(Slots& slots, uint32_t now)
    {
        Decision d;
        if (reserved) return d;
        // Room that can be made: an atlas nobody drew or asked for lately first (the longest idle); else the one whose fires
        // matter least (an atlas only preloaded, never drawn, matters least of all). A fresh atlas stays its hold time.
        int victim = -1;
        bool victimIdle = false;
        for (unsigned i = 0; i < slots.size(); ++i)
        {
            const Slot& s = *slots[i];
            if (s.state != Resident || now - s.readyAt < holdMs) continue;
            const bool idle = !inUse(s) && !current(s);
            if (victim < 0) { victim = int(i); victimIdle = idle; continue; }
            const Slot& v = *slots[victim];
            if (idle != victimIdle) { if (idle) { victim = int(i); victimIdle = true; } continue; }
            const bool lesser = idle ? (s.useFrame < v.useFrame)
                                     : (s.usePriority < v.usePriority || (s.usePriority == v.usePriority && s.useFrame < v.useFrame));
            if (lesser) victim = int(i);
        }
        // The waiting atlases, most important first: the first that fits is read; else room is made for it - in place of an
        // idle atlas, or (only for what a fire draws now, not a preload) of one whose fires clearly matter less. One that can
        // do neither waits, and the next one is looked at (a blocked big atlas does not hold back a small one that fits).
        unsigned lastPriority = 0;
        uint32_t lastSince = 0;
        int last = -1;
        for (unsigned tries = 0; tries < 8u; ++tries)
        {
            int best = -1;
            for (unsigned i = 0; i < slots.size(); ++i)
            {
                const Slot& s = *slots[i];
                if (s.state != Absent || !current(s) || (s.retryAfter && int32_t(now - s.retryAfter) < 0)) continue;
                if (s.bytes > budget) continue;
                // the order: priority (high first), then the longest waiting, then the slot order
                auto before = [](unsigned pa, uint32_t sa, int ia, unsigned pb, uint32_t sb, int ib) {
                    return pa != pb ? pa > pb : sa != sb ? sa < sb : ia < ib;
                };
                if (last >= 0 && !before(lastPriority, lastSince, last, s.demandPriority, s.demandSince, int(i))) continue;
                if (best >= 0)
                {
                    const Slot& b = *slots[best];
                    if (!before(s.demandPriority, s.demandSince, int(i), b.demandPriority, b.demandSince, best)) continue;
                }
                best = int(i);
            }
            if (best < 0) return d;
            Slot& want = *slots[best];
            if (used + want.bytes <= budget)
            {
                want.state = Reading;
                want.blocked = false;
                reserved = want.bytes;
                ++stats.admitted;
                d.read = best;
                return d;
            }
            if (victim >= 0 && (victimIdle || (want.demandWant && slots[victim]->usePriority + 1u < want.demandPriority)))
            {
                d.evict = victim;
                return d;
            }
            if (!want.blocked) { want.blocked = true; ++stats.blocked; }
            lastPriority = want.demandPriority;
            lastSince = want.demandSince;
            last = best;
        }
        return d;
    }
    void evicted(Slot& s, uint32_t now)
    {
        if (s.state != Resident) return;
        used -= std::min(used, s.bytes);
        --residentCount;
        s.state = Absent;
        s.useFrame = 0;
        s.retryAfter = now + retryMs;
        ++stats.evicted;
    }
    // the reader has the files: upload them only when a fire still wants them
    bool stillWanted(const Slot& s) const { return current(s) || inUse(s); }
    void dropped(Slot& s)
    {
        s.state = Absent;
        reserved = 0;
        ++stats.stale;
    }
    void resident(Slot& s, uint32_t now)
    {
        s.state = Resident;
        s.readyAt = now;
        s.useFrame = frame;
        s.usePriority = 0; // what it mattered before it left counts no more: only its draws from now on
        used += s.bytes;
        reserved = 0;
        ++residentCount;
        ++stats.uploaded;
        peak = std::max(peak, used);
        peakCount = std::max(peakCount, residentCount);
    }
    void failed(Slot& s, uint32_t now)
    {
        s.state = Invalid;
        reserved = 0;
        s.retryAfter = now + retryMs;
        ++stats.failed;
    }
};

// What a fire draws in a frame: its exact take, its family's resident stand-in, or (only while even that loads) the
// legacy picture it always had.
enum class Tier : uint8_t { Full = 0, Compact = 1, Legacy = 2 };
inline const char* tierName(Tier t) { return t == Tier::Full ? "full" : t == Tier::Compact ? "compact" : "legacy"; }
// How much a fire matters for loading: its size on the screen (box height / distance), 1 .. 9.
inline unsigned priorityOf(float onScreen, bool flare)
{
    const float k = std::clamp(onScreen, 0.f, 1.f);
    return 1u + unsigned(k * 7.f + .5f) + (flare ? 1u : 0u);
}
} // namespace PainterFireResidency
