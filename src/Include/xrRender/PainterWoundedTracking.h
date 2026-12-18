#pragma once

#include "KinematicsAnimated.h"

namespace painter_wounded
{
enum class GuardPhase : u8 { gaze, lift, hold };

struct TrackingTarget
{
	MotionID motion;
	const CBlend* blend = nullptr;
	Fvector point{};
	Fvector requested{};
	u32 updated = 0;
	u32 entered = 0;
	u32 posed = 0;
	int side = 0;
	GuardPhase phase = GuardPhase::gaze;
	bool released = false;
};

bool set_tracking_target(IKinematics& visual, const CBlend& blend, MotionID motion,
	const Fvector& local_head, int side, GuardPhase phase);
void release_tracking_target(IKinematics& visual);
bool tracking_phase(IKinematicsAnimated& visual, MotionID motion, int side, GuardPhase& phase);
}
