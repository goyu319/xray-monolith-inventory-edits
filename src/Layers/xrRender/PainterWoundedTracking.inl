#include "PainterWoundedTrackingMath.h"
#include "../../Include/xrRender/PainterWoundedAnimation.h"

namespace painter_wounded
{
namespace
{
const Fvector up{0.f, 1.f, 0.f};

bool writable_pose(IKinematics& k, u16 id)
{
	return id < k.LL_BoneCount() && k.LL_GetBoneVisible(id) &&
		!k.LL_GetBoneInstance(id).callback_overwrite() && _valid(k.LL_GetBoneInstance(id).mTransform);
}

void move_branch(IKinematics& k, const CBoneData& bone, const Fmatrix& delta)
{
	CBoneInstance& instance = k.LL_GetBoneInstance(bone.GetSelfID());
	if (instance.callback_overwrite())
		return;
	const Fmatrix model = instance.mTransform, hidden = instance.mTransformHidden;
	instance.mTransform.mul_43(delta, model);
	instance.mTransformHidden.mul_43(delta, hidden);
	instance.mRenderTransform.mul_43(instance.mTransform, bone.m2b_transform);
	for (const CBoneData* child : bone.children)
		move_branch(k, *child, delta);
}

void replace_branch_pose(IKinematics& k, u16 id, const Fmatrix& pose)
{
	Fmatrix inverse, delta;
	if (!inverse.invert_b(k.LL_GetBoneInstance(id).mTransform))
		return;
	delta.mul_43(pose, inverse);
	move_branch(k, k.LL_GetData(id), delta);
}

void pose_guard_arm(IKinematics& k, const Fmatrix& head, const Fvector& threat, int side, float weight)
{
	const u16 arm = k.LL_BoneID(side < 0 ? "bip01_l_upperarm" : "bip01_r_upperarm");
	const u16 forearm = k.LL_BoneID(side < 0 ? "bip01_l_forearm" : "bip01_r_forearm");
	const u16 hand = k.LL_BoneID(side < 0 ? "bip01_l_hand" : "bip01_r_hand");
	const u16 opposite = k.LL_BoneID(side < 0 ? "bip01_r_upperarm" : "bip01_l_upperarm");
	if (!writable_pose(k, arm) || !writable_pose(k, forearm) || !writable_pose(k, hand) || !writable_pose(k, opposite) ||
		k.LL_GetData(forearm).GetParentID() != arm || k.LL_GetData(hand).GetParentID() != forearm)
		return;
	Fmatrix upper = k.LL_GetTransform(arm), lower = k.LL_GetTransform(forearm), wrist = k.LL_GetTransform(hand);
	Fvector outside = Fvector().sub(upper.c, k.LL_GetTransform(opposite).c);
	outside.y = 0.f;
	outside = normalized(outside);
	if (outside.square_magnitude() < .90f)
		return;
	const Fvector desired_wrist = guard_wrist_point(head, threat, side);
	ArmSolution solution;
	if (!solve_guard_arm(upper.c, lower.c, wrist.c, desired_wrist, outside, weight, solution) ||
		!carry_rotation(upper, Fvector().sub(lower.c, upper.c), Fvector().sub(solution.elbow, upper.c)) ||
		!carry_rotation(lower, Fvector().sub(wrist.c, lower.c), Fvector().sub(solution.wrist, solution.elbow)))
		return;
	lower.c = solution.elbow;
	wrist.c = solution.wrist;
	// Stable anatomical axes measured in the private bank's native wrist basis.
	const float sign = side < 0 ? 1.f : -1.f;
	const Fvector digits{.95054f, -.29910f * sign, -.08373f};
	const Fvector palm{.10021f, .04019f * sign, .99415f};
	Fmatrix hand_axes, inverse, face, desired_orientation;
	if (direction_basis(palm, digits, hand_axes) && inverse.invert_b(hand_axes) &&
		direction_basis(threat, guard_digits(threat, side), face))
	{
		desired_orientation.mul_43(face, inverse);
		orient(wrist, desired_orientation, weight, 2.05f, true);
	}
	replace_branch_pose(k, arm, upper);
	replace_branch_pose(k, forearm, lower);
	replace_branch_pose(k, hand, wrist);
}

void pose_guard(IKinematics& k, const TrackingTarget& target, float gaze, float shield)
{
	const u16 head = k.LL_BoneID("bip01_head");
	if (!writable_pose(k, head))
		return;
	Fmatrix live = k.LL_GetTransform(head);
	const Fvector head_center = live.c;
	const Fvector threat = normalized(Fvector().sub(target.point, head_center));
	if (threat.square_magnitude() < .90f)
		return;
	Fmatrix goal;
	// Head-local +Z is optical forward; +X is skull up on the pinned rig.
	if (direction_basis(threat, up, goal) && orient(live, goal, gaze, 2.0f))
		replace_branch_pose(k, head, live);
	if (shield > .001f)
		pose_guard_arm(k, live, threat, target.side, shield);
}
}

bool set_tracking_target(IKinematics& visual, const CBlend& blend, MotionID motion,
	const Fvector& local_head, int side, GuardPhase phase)
{
	return static_cast<CKinematics&>(visual).PainterSetWoundedTarget(blend, motion, local_head, side, phase);
}

void release_tracking_target(IKinematics& visual)
{
	static_cast<CKinematics&>(visual).PainterReleaseWoundedTarget();
}

bool tracking_phase(IKinematicsAnimated& visual, MotionID motion, int side, GuardPhase& phase)
{
	if ((side != -1 && side != 1) || !motion.valid() ||
		!death_stumble::is_pinned_private_wounded_motion(visual, motion))
		return false;
	const char* names[] = {
		side < 0 ? "painter_wounded_look_left" : "painter_wounded_look_right",
		side < 0 ? "painter_wounded_shield_left" : "painter_wounded_shield_right",
		side < 0 ? "painter_wounded_shield_hold_left" : "painter_wounded_shield_hold_right",
	};
	for (unsigned i = 0; i < sizeof(names) / sizeof(names[0]); ++i)
	{
		if (death_stumble::pinned_private_wounded_motion(visual, names[i]) == motion)
		{
			phase = static_cast<GuardPhase>(i);
			return true;
		}
	}
	return false;
}
}

bool CKinematics::PainterSetWoundedTarget(const CBlend& blend, MotionID motion, const Fvector& point,
	int side, painter_wounded::GuardPhase phase)
{
	xrCriticalSectionTryGuard guard(UCalc_Mutex);
	if (!guard.owns_lock() || !_valid(point) || point.square_magnitude() > 9.f || (side != -1 && side != 1) ||
		!blend.playing || blend.motionID != motion || !blend.Callback || !blend.CallbackParam)
		return false;
	const u32 now = RDEVICE.dwTimeGlobal;
	auto& target = m_painter_wounded_track;
	const bool continuing = target.blend && target.side == side && now - target.updated < 320;
	if (!continuing)
	{
		target.entered = now;
		target.posed = now;
		target.point = point;
	}
	target.requested = point;
	target.motion = motion;
	target.blend = &blend;
	target.updated = now;
	target.side = side;
	target.phase = phase;
	target.released = false;
	return true;
}

void CKinematics::PainterReleaseWoundedTarget()
{
	xrCriticalSectionTryGuard guard(UCalc_Mutex);
	if (guard.owns_lock() && m_painter_wounded_track.blend && !m_painter_wounded_track.released)
	{
		m_painter_wounded_track.released = true;
		m_painter_wounded_track.updated = RDEVICE.dwTimeGlobal;
	}
}

void CKinematics::PainterApplyWoundedTarget()
{
	using namespace painter_wounded;
	auto& target = m_painter_wounded_track;
	if (!target.blend)
		return;
	const u32 now = RDEVICE.dwTimeGlobal;
	const u32 age = now - target.updated;
	const u32 grace = target.released ? 0 : 170;
	auto* animated = dcast_PKinematicsAnimated();
	if (age >= grace + 150 || !animated)
	{
		target = {};
		return;
	}
	struct FindOwner : IterateBlendsCallback
	{
		IKinematicsAnimated& visual;
		const TrackingTarget& target;
		const CBlend* found = nullptr;
		const CBlend* endpoint = nullptr;
		GuardPhase phase_next = GuardPhase::gaze;
		FindOwner(IKinematicsAnimated& animated, const TrackingTarget& value) : visual(animated), target(value) {}
		void operator()(CBlend& blend) override
		{
			if (!blend.Callback || !blend.CallbackParam || blend.blend_state() == CBlend::eFalloff)
				return;
			if (&blend == target.blend && blend.motionID == target.motion)
			{
				if (blend.playing)
				{
					found = &blend;
					phase_next = target.phase;
				}
				else if (blend.stop_at_end && blend.timeCurrent >= blend.timeTotal - SAMPLE_SPF - EPS)
					endpoint = &blend;
				return;
			}
			GuardPhase stage;
			if (target.released || found || !blend.playing || !tracking_phase(visual, blend.motionID, target.side, stage))
				return;
			if ((target.phase == GuardPhase::gaze && stage == GuardPhase::lift) ||
				(target.phase == GuardPhase::lift && stage == GuardPhase::hold) ||
				(target.phase == GuardPhase::hold && stage == GuardPhase::hold))
			{
				found = &blend;
				phase_next = stage;
			}
		}
	} owner(*animated, target);
	animated->LL_IterateBlends(owner);
	if (!owner.found)
		owner.found = owner.endpoint;
	else
		target.phase = owner.phase_next;
	if (!owner.found)
		return;
	target.blend = owner.found;
	target.motion = owner.found->motionID;
	const float delta = float(std::min(now - target.posed, 50u));
	const Fvector previous = target.point;
	target.point.lerp(previous, target.requested, 1.f - std::exp(-.022f * delta));
	target.posed = now;
	const float fade = 1.f - unit_ease((float(age) - float(grace)) / 150.f);
	const float gaze = fade * unit_ease(float(now - target.entered) / 125.f);
	const CBlend& blend = *owner.found;
	float arm = 0.f;
	if (target.phase == GuardPhase::hold)
		arm = gaze;
	else if (target.phase == GuardPhase::lift && blend.timeTotal > .08f)
		arm = gaze * unit_ease((blend.timeCurrent / blend.timeTotal - .38f) / .44f);
	if (gaze > .001f)
		pose_guard(*this, target, gaze, arm);
}
