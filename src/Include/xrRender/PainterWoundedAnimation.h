#pragma once

#include "KinematicsAnimated.h"

namespace death_stumble
{
MotionID pinned_private_wounded_motion(IKinematicsAnimated& animated, LPCSTR name);
bool is_pinned_private_wounded_motion(IKinematicsAnimated& animated, MotionID motion);
}
