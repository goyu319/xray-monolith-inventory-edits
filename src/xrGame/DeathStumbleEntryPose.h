#pragma once

#include "DeathStumbleEntryCurve.h"

// Included after the engine bone definitions in the two owning sources.
struct DeathStumbleEntryPose
{
	xr_vector<Fmatrix> model;
	Fmatrix owner;
	Fmatrix rebase;
	Fvector incoming_velocity;
	Fvector drift;
	const IKinematics* rig = nullptr;
	bool rebased = false;

	bool capture(IKinematics& k, const Fmatrix& world, const Fvector& velocity)
	{
		xrCriticalSectionTryGuard guard(k.UCalc_Mutex);
		const u16 count = k.LL_BoneCount();
		if (!guard.owns_lock() || !count || count > 256 || !rigid(world) || !_valid(velocity))
			return false;
		model.resize(count);
		for (u16 i = 0; i < count; ++i)
		{
			model[i] = k.LL_GetBoneInstance(i).mTransform;
			if (!rigid(model[i]))
				return false;
		}
		owner = world;
		incoming_velocity = velocity;
		rig = &k;
		return true;
	}

	bool align(IKinematics& k, const Fmatrix& world)
	{
		if (&k != rig || model.size() != k.LL_BoneCount() || !rigid(world))
			return false;
		Fmatrix inverse;
		if (!inverse.invert_b(world))
			return false;
		rebased = owner.i.distance_to_sqr(world.i) > 1.e-12f ||
			owner.j.distance_to_sqr(world.j) > 1.e-12f ||
			owner.k.distance_to_sqr(world.k) > 1.e-12f ||
			owner.c.distance_to_sqr(world.c) > 1.e-12f;
		rebase.mul_43(inverse, owner);
		// Large relocations or teleports stay on the existing motion path.
		if (rebase.c.square_magnitude() > .1225f || rebase.k.z < .7071f)
			return false;
		inverse.transform_dir(drift, Fvector().set(incoming_velocity.x, 0.f, incoming_velocity.z));
		return _valid(drift);
	}

	void apply(IKinematics& k, float elapsed) const
	{
		const float weight = death_stumble::entry_blend_weight(elapsed);
		if (weight < 1.f)
			apply_bone(k, k.LL_GetData(0), Fidentity, Fidentity, _max(0.f, elapsed), weight);
	}

private:
	static bool rigid(const Fmatrix& m)
	{
		return _valid(m) && _abs(m.i.square_magnitude() - 1.f) < .08f &&
			_abs(m.j.square_magnitude() - 1.f) < .08f && _abs(m.k.square_magnitude() - 1.f) < .08f &&
			Fvector().crossproduct(m.i, m.j).dotproduct(m.k) > .92f;
	}

	void apply_bone(IKinematics& k, const CBoneData& bone, const Fmatrix& clip_parent,
		const Fmatrix& blended_parent, float elapsed, float weight) const
	{
		const u16 id = bone.GetSelfID();
		const u16 parent = bone.GetParentID();
		CBoneInstance& instance = k.LL_GetBoneInstance(id);
		const Fmatrix clip = instance.mTransform;
		Fmatrix inverse_clip_parent;
		if (!inverse_clip_parent.invert_b(clip_parent))
			return;
		Fmatrix local_clip;
		local_clip.mul_43(inverse_clip_parent, clip);
		if (!k.LL_GetBoneVisible(id) || !rigid(local_clip))
		{
			Fmatrix hidden;
			hidden.mul_43(inverse_clip_parent, instance.mTransformHidden);
			instance.mTransform.mul_43(blended_parent, local_clip);
			instance.mTransformHidden.mul_43(blended_parent, hidden);
		}
		else
		{
			if (weight == 0.f)
			{
				instance.mTransform = model[id];
				if (rebased)
					instance.mTransform.mul_43(rebase, model[id]);
			}
			else
			{
				Fmatrix local_live;
				if (parent == BI_NONE)
				{
					local_live = model[id];
					if (rebased)
						local_live.mul_43(rebase, model[id]);
					local_live.c.mad(drift, elapsed);
				}
				else
				{
					Fmatrix inverse_live_parent;
					inverse_live_parent.invert(model[parent]);
					local_live.mul_43(inverse_live_parent, model[id]);
				}
				Fquaternion live_rotation, clip_rotation, rotation;
				live_rotation.set(local_live).normalize();
				clip_rotation.set(local_clip).normalize();
				rotation.slerp(live_rotation, clip_rotation, weight).normalize();
				Fmatrix local;
				local.rotation(rotation);
				local.c.lerp(local_live.c, local_clip.c, weight);
				instance.mTransform.mul_43(blended_parent, local);
			}
			instance.mTransformHidden = instance.mTransform;
		}
		instance.mRenderTransform.mul_43(instance.mTransform, bone.m2b_transform);
		for (const CBoneData* child : bone.children)
			apply_bone(k, *child, clip, instance.mTransform, elapsed, weight);
	}
};
