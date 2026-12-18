#include <algorithm>
#include <cmath>

namespace death_stumble
{
namespace
{
struct UpperJoint
{
	LPCSTR name;
	float influence;
	float radians;
};

constexpr UpperJoint joints[] = {
	{"bip01_spine2", .75f, .30f},
	{"bip01_neck", .60f, .30f},
	{"bip01_head", .80f, .35f},
	{"bip01_l_clavicle", .75f, .35f}, {"bip01_r_clavicle", .75f, .35f},
	{"bip01_l_upperarm", 1.f, .50f}, {"bip01_r_upperarm", 1.f, .50f},
	{"bip01_l_forearm", .85f, .48f}, {"bip01_r_forearm", .85f, .48f},
	{"bip01_l_hand", .55f, .32f}, {"bip01_r_hand", .55f, .32f},
};

bool below_joint(IKinematics& skeleton, u16 child, u16 parent)
{
	const u16 count = skeleton.LL_BoneCount();
	for (u16 depth = 0; child < count && depth < count; ++depth)
	{
		if (child == parent)
			return true;
		child = skeleton.LL_GetData(child).GetParentID();
	}
	return false;
}

bool apply_secondary_rotation(Fmatrix& local, Fquaternion secondary, float weight, float cap)
{
	if (!_valid(local) || !_valid(secondary) || secondary.magnitude() < 1.e-6f ||
		_abs(local.i.square_magnitude() - 1.f) > .05f ||
		_abs(local.j.square_magnitude() - 1.f) > .05f ||
		_abs(local.k.square_magnitude() - 1.f) > .05f ||
		Fvector().crossproduct(local.i, local.j).dotproduct(local.k) < .94f)
		return false;
	Fquaternion primary;
	primary.set(local).normalize();
	secondary.normalize();
	const float dot = primary.x * secondary.x + primary.y * secondary.y +
		primary.z * secondary.z + primary.w * secondary.w;
	const float absolute_dot = std::clamp(std::abs(dot), 0.f, 1.f);
	if (absolute_dot >= .999999f)
		return false;
	const float travel = 2.f * std::acos(absolute_dot);
	Fquaternion blended;
	blended.slerp(primary, secondary, std::min(weight, cap / travel)).normalize();
	const Fvector translation = local.c;
	local.mk_xform(blended, translation);
	return true;
}

class UpperMix
{
	CKinematicsAnimated& animated;
	IKinematics& skeleton;
	CBlend sample{};
	u16 ids[sizeof(joints) / sizeof(joints[0])]{};
	float weight;
	bool mixed = false;

	bool mix_joint(u16 id, Fmatrix& local)
	{
		for (size_t i = 0; i < sizeof(ids) / sizeof(ids[0]); ++i)
		{
			if (ids[i] != id)
				continue;
			CMotion* motion = animated.LL_GetMotion(sample.motionID, id);
			if (!motion)
				return false;
			const u32 count = motion->get_count();
			// The decoder wraps its next frame by modulo. Never cross that boundary.
			if (count < 2 || sample.timeCurrent * float(SAMPLE_FPS) >= float(count - 1) ||
				motion->_keysR.size() < (motion->test_flag(flRKeyAbsent) ? 1u : count))
				return false;
			if (motion->test_flag(flTKeyPresent) &&
				(motion->test_flag(flTKey16IsBit) ? motion->_keysT16.size() : motion->_keysT8.size()) < count)
				return false;
			CKey key;
			Dequantize(key, sample, *motion);
			return apply_secondary_rotation(local, key.Q, weight * joints[i].influence, joints[i].radians);
		}
		return false;
	}

	void visit(const CBoneData& bone, const Fmatrix& primary_parent, const Fmatrix& mixed_parent, bool parent_changed)
	{
		const u16 id = bone.GetSelfID();
		CBoneInstance& instance = skeleton.LL_GetBoneInstance(id);
		// Preserve ownership of this branch, including bones controlled by the callback.
		if (instance.callback() || instance.callback_param() || instance.callback_overwrite())
			return;
		const Fmatrix primary = instance.mTransform;
		Fmatrix inverse;
		if (!_valid(primary_parent) || !_valid(primary) || !inverse.invert_b(primary_parent))
			return;
		Fmatrix local;
		local.mul_43(inverse, primary);
		const bool visible = skeleton.LL_GetBoneVisible(id);
		const bool changed = visible && mix_joint(id, local);
		mixed |= changed;
		if (parent_changed || changed)
		{
			instance.mTransform.mul_43(mixed_parent, local);
			if (visible)
				instance.mTransformHidden = instance.mTransform;
			else
			{
				Fmatrix hidden;
				hidden.mul_43(inverse, instance.mTransformHidden);
				instance.mTransformHidden.mul_43(mixed_parent, hidden);
			}
			instance.mRenderTransform.mul_43(instance.mTransform, bone.m2b_transform);
		}
		for (const CBoneData* child : bone.children)
			visit(*child, primary, instance.mTransform, parent_changed || changed);
	}

public:
	UpperMix(CKinematicsAnimated& model, MotionID secondary, float time, float amount)
		: animated(model), skeleton(model), weight(std::min(amount, .45f))
	{
		sample.motionID = secondary;
		sample.timeCurrent = time;
	}

	bool apply()
	{
		const u16 count = skeleton.LL_BoneCount();
		if (!count || count > 256)
			return false;
		for (size_t i = 0; i < sizeof(ids) / sizeof(ids[0]); ++i)
			ids[i] = skeleton.LL_BoneID(joints[i].name);
		const u16 chest = ids[0];
		const u16 pelvis = skeleton.LL_BoneID("bip01_pelvis");
		if (chest >= count || pelvis >= count || chest == pelvis || !below_joint(skeleton, chest, pelvis))
			return false;
		static constexpr LPCSTR lower[] = {
			"bip01_l_thigh", "bip01_r_thigh", "bip01_l_calf", "bip01_r_calf",
			"bip01_l_foot", "bip01_r_foot", "bip01_l_toe0", "bip01_r_toe0",
		};
		for (size_t i = 0; i < sizeof(lower) / sizeof(lower[0]); ++i)
		{
			const u16 id = skeleton.LL_BoneID(lower[i]);
			if (id >= count && i >= 6)
				continue; // Some compatible skeletons have no separate toe bones.
			if (id >= count || !below_joint(skeleton, id, pelvis) || below_joint(skeleton, id, chest))
				return false;
		}
		const auto& bone = skeleton.LL_GetData(chest);
		const u16 parent = bone.GetParentID();
		if (parent >= count)
			return false;
		const Fmatrix parent_pose = skeleton.LL_GetBoneInstance(parent).mTransform;
		visit(bone, parent_pose, parent_pose, false);
		return mixed;
	}
};
}

bool mix_upper_body(IKinematicsAnimated& visual, MotionID secondary, float authored_time, float weight)
{
	if (!secondary.valid() || !std::isfinite(authored_time) || authored_time < 0.f ||
		!std::isfinite(weight) || weight <= 0.f)
		return false;
	auto& animated = static_cast<CKinematicsAnimated&>(visual);
	if (!animated.LL_BoneCount() || secondary.slot >= animated.LL_MotionsSlotCount() ||
		secondary.idx >= animated.LL_MotionsSlot(secondary.slot).motion_defs()->size())
		return false;
	auto* definition = animated.LL_GetMotionDef(secondary);
	if (!definition || !definition->StopAtEnd() || definition->bone_or_part != BI_NONE)
		return false;
	const CMotion* root = animated.LL_GetMotion(secondary, 0);
	if (!root || root->get_count() < 2 || authored_time * float(SAMPLE_FPS) >= float(root->get_count() - 1))
		return false;
	return UpperMix(animated, secondary, authored_time, weight).apply();
}
}
