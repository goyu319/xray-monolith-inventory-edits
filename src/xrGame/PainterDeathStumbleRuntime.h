#pragma once

#include "DeathStumblePolicy.h"
#include "DeathStumbleImpact.h"
#include "DeathStumbleVariety.h"
#include <cstring>
#include "PainterDeathStumblePlants.h"
namespace death_stumble
{
#include "StumblePlantTracks.inl"
}
#include "../Include/xrRender/PainterDeathStumbleAnimation.h"

// Included by CharacterPhysicsSupport.cpp after the complete game types.
extern int painter_death_stumble;
void painter_death_stumble_ready();

namespace
{
bool stumble_lua_ready = true; // the menu switch alone enables it; the Lua guard still registers
u32 stumble_sequence = 0;

struct StumbleMotion
{
	const char* name;
	death_stumble::Family family;
	type_motion::edirection from;
	unsigned first_ms;
	unsigned last_ms;
};

// Optional clips use authored contact windows. Legacy candidates use a short
// conservative window and the same in-motion support and collision checks.
#include "DeathStumbleMotions.inl"
const death_stumble::StumblePlantTrack* stumble_track(const char* motion)
{
	for (const auto& track : death_stumble::stumble_plant_tracks)
		if (std::strcmp(motion, track.name) == 0)
			return &track;
	return nullptr;
}

struct StumbleSelection
{
	death_stumble::Plan plan{death_stumble::Route::existing};
	MotionID motion;
	float yaw = 0.f;
	const death_stumble::StumblePlantTrack* plants = nullptr;
	float playback_rate = 1.f;
	MotionID overlay;
	float overlay_weight = 0.f;
	const char* why = "not_tried";
};

bool stumble_hit_type(ALife::EHitType type)
{
	return type == ALife::eHitTypeFireWound || type == ALife::eHitTypeWound ||
		type == ALife::eHitTypeWound_2 || type == ALife::eHitTypeStrike ||
		type == ALife::eHitTypeExplosion;
}

bool has_stumble_bones(IKinematics& k)
{
	static const char* const required[] = {
		"bip01_pelvis", "bip01_spine", "bip01_head",
		"bip01_l_foot", "bip01_r_foot", "bip01_l_calf", "bip01_r_calf",
	};
	for (const char* name : required)
	{
		const u16 bone = k.LL_BoneID(name);
		if (bone == BI_NONE || bone >= k.LL_BoneCount() || !k.LL_GetBoneVisible(bone))
			return false;
	}
	return true;
}

MotionID resolve_stumble_motion(IKinematicsAnimated& animated, const char* name)
{
	if (std::strncmp(name, "painter_death_", 14) != 0)
		return animated.LL_MotionID(name);
	return death_stumble::pinned_private_motion(animated, name);
}


struct StumbleVariationPair
{
	const char* primary;
	const char* overlay;
};
#include "StumbleVariationPairs.inl"

struct StumbleAccent
{
	MotionID motion;
	float weight = 0.f;
};

StumbleAccent select_stumble_accent(IKinematicsAnimated& animated, const char* primary,
	MotionID primary_motion, u32 seed, float severity, unsigned& previous)
{
	const float weight = death_stumble::overlay_weight(seed, severity);
	if (!weight)
		return {};

	constexpr unsigned count = sizeof(stumble_variation_pairs) / sizeof(stumble_variation_pairs[0]);
	death_stumble::ClipChoice choices[count];
	MotionID motions[count];
	unsigned found = 0;
	for (unsigned i = 0; i < count; ++i)
	{
		const auto& pair = stumble_variation_pairs[i];
		if (std::strcmp(pair.primary, primary) != 0)
			continue;
		const MotionID motion = resolve_stumble_motion(animated, pair.overlay);
		if (!motion.valid() || motion == primary_motion)
			continue;
		auto* def = animated.LL_GetMotionDef(motion);
		if (!def || !def->StopAtEnd() || def->bone_or_part != BI_NONE ||
			!_valid(def->Speed()) || def->Speed() <= .01f)
			continue;
		if (animated.get_animation_length(motion) * def->Speed() <= .53f)
			continue;
		motions[i] = motion;
		choices[found++] = {i, 1};
	}
	const unsigned index = death_stumble::choose_clip(choices, found,
		death_stumble::mixed(seed ^ 0xfb35413bu), previous);
	if (index == death_stumble::no_clip)
		return {};
	previous = index;
	return {motions[index], weight};
}

StumbleSelection select_stumble(CEntityAlive& owner, CPhysicsShell& shell, const SHit& hit,
	const Fvector& velocity, bool grounded, bool crouching)
{
	using namespace death_stumble;
	StumbleSelection existing;
	existing.why = "rig";
	auto* visual = owner.Visual();
	auto* animated = visual ? visual->dcast_PKinematicsAnimated() : nullptr;
	auto* k = visual ? visual->dcast_PKinematics() : nullptr;
	if (!animated || !k || shell.PKinematics() != k || !has_stumble_bones(*k))
		return existing;
	if (!g_pGameLevel || !physics_world() || physics_world()->Processing() ||
		!_valid(velocity) || !_valid(hit.direction()) || !_valid(hit.phys_impulse()))
	{
		existing.why = "physics_busy";
		return existing;
	}

	const u32 sequence = ++stumble_sequence;
	static const u32 session_salt = mixed(Device.dwTimeContinual ^ 0x82c51f4du);
	const u32 seed = mixed(session_salt ^ mixed(sequence) ^ (u32(owner.ID()) << 16) ^ owner.GetLevelDeathTime());
	const bool unsafe = !grounded || hit.type() == ALife::eHitTypeExplosion ||
		_abs(velocity.y) > 1.25f || hit.phys_impulse() > 80.f;
	const unsigned active = imotion_position::active_death_stumbles();
	if (unsafe || active >= max_active_hybrids)
		return {choose({Family::standing, true, true, true, false, unsafe, active, 0, 0}, seed), MotionID(), 0.f,
			nullptr, 1.f, MotionID(), 0.f, unsafe ? (!grounded ? "not_grounded" : hit.type() == ALife::eHitTypeExplosion ? "explosion" : _abs(velocity.y) > 1.25f ? "falling" : "impulse_over_80") : "too_many_active"};

	// Keep the current crouch death until a low-entry clip has certified contacts.
	if (crouching)
	{
		existing.why = "crouching";
		return existing;
	}
	const float hx = hit.direction().x;
	const float hz = hit.direction().z;
	if (hx * hx + hz * hz < 0.01f)
	{
		existing.why = "vertical_hit";
		return existing;
	}
	float yaw = 0.f;
	const type_motion::edirection direction = type_motion::dir(owner, hit, yaw);
	const float horizontal_speed_sq = velocity.x * velocity.x + velocity.z * velocity.z;
	Fvector forward = owner.XFORM().k;
	forward.y = 0.f;
	forward.normalize_safe();
	const float forward_speed = velocity.dotproduct(forward);
	const bool running = horizontal_speed_sq > 2.6f * 2.6f &&
		forward_speed > 2.4f && direction != type_motion::left && direction != type_motion::right;
	const Family family = running ? Family::running :
		((direction == type_motion::left || direction == type_motion::right ||
			direction == type_motion::front) ? Family::lateral : Family::standing);
	const float delivered_damage = hit.painter_effective_power_valid ?
		hit.painter_effective_power : hit.damage();
	const auto impact = impact_response(delivered_damage, hit.phys_impulse());
	constexpr unsigned count = sizeof(stumble_motions) / sizeof(stumble_motions[0]);
	struct Prepared
	{
		MotionID motion;
		const StumblePlantTrack* track;
		unsigned first;
		unsigned last;
	};
	Prepared prepared[count];
	ClipChoice choices[count];
	unsigned found = 0;
	for (unsigned i = 0; i < count; ++i)
	{
		const auto& candidate = stumble_motions[i];
		if (candidate.family != family ||
			(candidate.from != type_motion::not_definite && candidate.from != direction))
			continue;
		const MotionID motion = resolve_stumble_motion(*animated, candidate.name);
		if (!motion.valid())
			continue;
		auto* definition = animated->LL_GetMotionDef(motion);
		if (!definition || !definition->StopAtEnd() || definition->bone_or_part != BI_NONE ||
			!_valid(definition->Speed()) || definition->Speed() <= .01f)
			continue;
		const float speed = definition->Speed() * impact.playback_rate;
		const float duration = animated->get_animation_length(motion) / impact.playback_rate;
		if (!_valid(duration) || duration < .18f)
			continue;
		// Clip windows mark authored poses. Convert them to real elapsed time
		// before choosing so a faster clip cannot hand off outside that window.
		const unsigned first = static_cast<unsigned>(std::ceil(_min(641.f, float(candidate.first_ms) / speed)));
		const float last_safe = float(candidate.last_ms) / speed;
		const unsigned last = static_cast<unsigned>(_min(_min((duration - .07f) * 1000.f, 640.f), last_safe));
		if (std::max(first, profile(family).first_ms) >= std::min(last, profile(family).last_ms))
			continue;
		const auto* track = stumble_track(candidate.name);
		const bool has_recovery = track && track->count && track->plants[0].time * 1000.f / speed <= float(last);
		const unsigned weight = 2u + static_cast<unsigned>(5.f *
			(has_recovery ? 1.f - impact.severity : impact.severity));
		prepared[i] = {motion, track, first, last};
		choices[found++] = {i, weight};
	}
	const unsigned index = choose_clip(choices, found, mixed(seed ^ 0xc85a7c19u));
	if (index == no_clip)
	{
		existing.why = "no_clip";
		return existing;
	}

	const auto& selected = prepared[index];
	Plan plan = choose({family, true, true, true, true, false, active, selected.first, selected.last}, seed);
	StumbleAccent accent;
	if (plan.route == Route::hybrid)
	{
		plan.selected_ms = impact_selected_ms(plan.first_safe_ms, plan.selected_ms, plan.deadline_ms, impact);
		static unsigned last_accent[count]{};
		unsigned previous = last_accent[index] ? last_accent[index] - 1 : no_clip;
		accent = select_stumble_accent(*animated, stumble_motions[index].name, selected.motion,
			seed, impact.severity, previous);
		if (accent.motion.valid())
			last_accent[index] = previous + 1;
	}
	return {plan, selected.motion, clampr(yaw, -.20f, .20f), selected.track,
		impact.playback_rate, accent.motion, accent.weight, plan.route == Route::hybrid ? "chosen" : "chance"};
}
}
