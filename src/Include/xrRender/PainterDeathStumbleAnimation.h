#pragma once

#include "KinematicsAnimated.h"

namespace death_stumble
{
MotionID pinned_private_motion(IKinematicsAnimated& animated, LPCSTR name);
bool predict_foot(IKinematicsAnimated& animated, const CBlend& blend, u16 bone,
    float time, float yaw, Fvector& point);
bool mix_upper_body(IKinematicsAnimated& animated, MotionID secondary, float authored_time, float weight);
}
