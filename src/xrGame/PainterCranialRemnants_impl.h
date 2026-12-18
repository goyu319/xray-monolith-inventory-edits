#pragma once
// Head and neck remnants keep ordinary shell articulation. Painter never softens
// their joints or widens their limits after damage. The publication interface is
// retained so initial and continued pieces share the same no-hanging policy.
#include "painter_voxel/LiveDamageWorker.h"
namespace painter_cranial_remnants {
inline void forget(CPhysicsShellHolder&){}
inline bool has_pending(CPhysicsShellHolder&){return false;}
inline bool poll(CPhysicsShellHolder&){return false;}
inline bool committed(CPhysicsShellHolder&,const std::vector<gfy_live::JointDamage>&,
    const std::vector<gfy_live::ImpactResult>&,const gfy_live::CranialDamage&,u64){return false;}
}
