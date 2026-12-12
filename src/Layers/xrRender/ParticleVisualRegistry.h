#pragma once
// GOYU 2026-12-12: live particle visuals (CParticleEffect / CParticleGroup), so the deferred model delete queue
// (CModelPool::DeleteQueuedDeffer, fed by particle groups' children) can skip a pointer whose visual is already
// gone instead of calling Depart on freed memory (k02_trucks_cemetery load crashes, 2026-12-12).
#include <unordered_set>
namespace particle_visual_registry
{
inline xrCriticalSection& lock() { static xrCriticalSection* cs = xr_new<xrCriticalSection>(); return *cs; }
inline std::unordered_set<const void*>& live() { static auto* s = xr_new<std::unordered_set<const void*>>(); return *s; }
inline void born(const void* v) { xrCriticalSectionGuard g(&lock()); live().insert(v); }
inline void died(const void* v) { xrCriticalSectionGuard g(&lock()); live().erase(v); }
inline bool tracked(const void* v) { xrCriticalSectionGuard g(&lock()); return live().count(v) != 0; }
}
