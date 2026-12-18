namespace
{
unsigned active_stumble_count = 0;
}

unsigned imotion_position::active_death_stumbles()
{
	return active_stumble_count;
}

void imotion_position::configure_death_stumble(const death_stumble::Plan& plan,
	const death_stumble::StumblePlantTrack* plants, float playback_rate, MotionID overlay, float overlay_weight)
{
	m_stumble_plan = plan;
	m_stumble_plants = plants;
	m_stumble_playback_rate = playback_rate;
	m_stumble_overlay = overlay;
	m_stumble_overlay_weight = overlay_weight;
}

void imotion_position::retain_stumble_impulse(const SHit& hit)
{
	m_stumble_impulse.origin = hit.bone_space_position();
	m_stumble_impulse.direction = hit.direction();
	m_stumble_impulse.force = hit.phys_impulse();
	m_stumble_impulse.bone = hit.bone();
	m_stumble_impulse.type = unsigned(hit.type());
}

void imotion_position::leave_death_stumble()
{
	if (!m_stumble_counted)
		return;
	auto* K = smart_cast<IKinematicsAnimated*>(shell->PKinematics());
	if (K)
		prepare_stumble_release(*K);
	m_stumble_normal_exit = true;
	switch_to_free();
}

void imotion_position::prepare_stumble_release(IKinematicsAnimated& K)
{
	// Keep the last committed physical pose and sample the clip a little
	// further ahead for the existing per-element velocity transfer.
	force_calculate_bones(K);
	shell->ToAnimBonesPositions(shell_motion_has_history ? mh_not_clear : mh_unspecified);
	shell_motion_has_history = true;
	advance_animation(end_delta, K);
}

#include "PainterDeathStumbleFootfall.inl"

void imotion_position::finish_death_stumble(IKinematicsAnimated& K)
{
	if (!m_stumble_counted)
		return;
	m_stumble_counted = false;
	VERIFY(active_stumble_count);
	--active_stumble_count;

	// This motion exits before its authored end. Explicitly unhook just
	// our own outstanding part callbacks before the owner can be retired.
	struct ClearOwner : IterateBlendsCallback
	{
		interactive_motion* owner;
		PlayCallback callback;
		ClearOwner(interactive_motion* value, PlayCallback function):owner(value),callback(function){}
		void operator()(CBlend& item) override
		{
			if (item.Callback == callback && item.CallbackParam == owner)
			{
				item.stop_at_end_callback = FALSE;
				item.Callback = nullptr;
				item.CallbackParam = nullptr;
			}
		}
	} clear(this, anim_callback);
	K.LL_IterateBlends(clear);

	const auto& impulse = m_stumble_impulse;
	IKinematics* bones = shell->PKinematics();
	if (m_stumble_normal_exit && impulse.force > 0.f && _valid(impulse.force) &&
		_valid(impulse.origin) && _valid(impulse.direction) && impulse.bone != BI_NONE &&
		bones && impulse.bone < bones->LL_BoneCount() && bones->LL_GetBoneVisible(impulse.bone))
	{
		shell->applyHit(impulse.origin, impulse.direction, impulse.force,
			impulse.bone, static_cast<ALife::EHitType>(impulse.type));
	}
	m_stumble_impulse.force = 0.f;
}
