#include "PainterWoundedChecks.h"
#include "../Include/xrRender/PainterWoundedTracking.h"
#include "animation_movement_controller.h"
#include "level.h"
#include "stalker_animation_manager.h"
#include "stalker_movement_manager_smart_cover.h"
#include "../xrEngine/GameMtlLib.h"
#include <cstring>

#if __has_include("../Include/xrRender/PainterWoundedAnimation.h")
#include "../Include/xrRender/PainterWoundedAnimation.h"
#endif

namespace
{
CAI_Stalker* wound_stalker(CScriptGameObject* self)
{
	return self && g_pGameLevel && IsGameTypeSingle() ? smart_cast<CAI_Stalker*>(&self->object()) : nullptr;
}

bool wound_eligible(CAI_Stalker& npc)
{
	return npc.Local() && npc.g_Alive() && npc.wounded() && !npc.getDestroy() &&
		!npc.use_simplified_visual() && !npc.critically_wounded() &&
		!npc.movement().current_params().cover() && !npc.animation().global_selector();
}

bool world_direction(CAI_Stalker& npc, Fvector& forward, Fvector& side)
{
	const Fvector direction = npc.XFORM().k;
	if (!_valid(direction) || _abs(direction.y) > .12f || direction.square_magnitude() < .81f)
		return false;
	forward.set(direction.x, 0.f, direction.z).normalize_safe();
	side.set(forward.z, 0.f, -forward.x);
	return _valid(forward) && _valid(side);
}

const SGameMtl* ground_material(u32 material)
{
	return material < GMLib.CountMaterial() ? GMLib.GetMaterialByIdx(static_cast<u16>(material)) : nullptr;
}

painter_wounded::GroundCheck level_support(CObjectSpace& space, CDB::COLLIDER& query,
	const Fvector& pose, float& height)
{
	using painter_wounded::GroundCheck;
	const Fvector down{0.f, -1.f, 0.f};
	Fvector start = pose;
	start.y += .30f;
	const auto* model = space.GetStaticModel();
	if (!model)
		return GroundCheck::missing_floor;
	query.ray_query(model, start, down, .55f);
	const CDB::RESULT* nearest = nullptr;
	for (const auto& hit : query.r_vec())
	{
		if (!_valid(hit.range) || hit.range < 0.f)
			continue;
		const auto* material = ground_material(hit.material);
		if (material && material->Flags.test(SGameMtl::flPassable) && !material->Flags.test(SGameMtl::flInjurious))
			continue;
		if (!nearest || hit.range < nearest->range)
			nearest = &hit;
	}
	if (!nearest || nearest->id < 0 || nearest->id >= model->get_tris_count())
		return GroundCheck::missing_floor;
	const auto* material = ground_material(nearest->material);
	if (!material || material->Flags.test(SGameMtl::flInjurious))
		return GroundCheck::unsafe_floor;

	Fvector normal;
	normal.mknormal(nearest->verts[0], nearest->verts[1], nearest->verts[2]);
	if (!_valid(normal) || normal.y < .85f)
		return GroundCheck::steep_floor;
	height = .30f - nearest->range;
	return GroundCheck::ready;
}

LPCSTR corridor_blocker(CObjectSpace& space, CObject& npc, const Fobb& shape)
{
	CDB::COLLIDER collision;
	// This engine's OBB implementation reads box_mode for its exact test.
	collision.box_options(CDB::OPT_FULL_TEST);
	collision.obb_query(space.GetStaticModel(), shape);
	for (const auto& hit : collision.r_vec())
	{
		const auto* material = ground_material(hit.material);
		if (!material || material->Flags.test(SGameMtl::flInjurious) || !material->Flags.test(SGameMtl::flPassable))
			return "static_clearance";
	}

	xr_vector<CObject*> nearby;
	space.GetNearest(nearby, shape.m_translate, shape.m_halfsize.magnitude(), &npc);
	for (auto* object : nearby)
	{
		if (object->getDestroy() || !object->getEnabled() || object->H_Root() == &npc)
			continue;
		const auto& sphere = object->SpatialComponent->spatial.sphere;
		const Fvector delta = Fvector().sub(sphere.P, shape.m_translate);
		if (!_valid(delta) || !_valid(sphere.R) || sphere.R < 0.f)
			return "dynamic_clearance";
		if (painter_wounded::sphere_intersects_box(delta.dotproduct(shape.m_rotate.i), delta.y,
			delta.dotproduct(shape.m_rotate.k), shape.m_halfsize.x, shape.m_halfsize.y, shape.m_halfsize.z, sphere.R))
			return "dynamic_clearance";
	}
	return nullptr;
}
bool gaze_bones(CObject& object, Fvector& head, Fvector* anatomical_right = nullptr)
{
	auto* visual = object.Visual();
	auto* k = visual ? visual->dcast_PKinematics() : nullptr;
	if (!k)
		return false;
	xrCriticalSectionTryGuard guard(k->UCalc_Mutex);
	if (!guard.owns_lock())
		return false;
	const auto bone = k->LL_BoneID("bip01_head");
	if (bone >= k->LL_BoneCount() || (anatomical_right && !k->LL_GetBoneVisible(bone)))
		return false;
	object.XFORM().transform_tiny(head, k->LL_GetTransform(bone).c);
	if (!_valid(head) || head.distance_to_sqr(object.Position()) > 4.f)
		return false;
	if (!anatomical_right)
		return true;
	const u16 left = k->LL_BoneID("bip01_l_clavicle"), right = k->LL_BoneID("bip01_r_clavicle");
	if (left >= k->LL_BoneCount() || right >= k->LL_BoneCount() ||
		!k->LL_GetBoneVisible(left) || !k->LL_GetBoneVisible(right))
		return false;
	const Fvector local_side = Fvector().sub(k->LL_GetTransform(right).c, k->LL_GetTransform(left).c);
	object.XFORM().transform_dir(*anatomical_right, local_side);
	anatomical_right->y = 0.f;
	return _valid(*anatomical_right) && anatomical_right->square_magnitude() > .0016f;
}

MotionID wound_private_clip(CAI_Stalker& npc, LPCSTR name)
{
#if __has_include("../Include/xrRender/PainterWoundedAnimation.h")
	if (name && std::strncmp(name, "painter_wounded_", 16) == 0 && npc.Visual())
	{
		auto* animated = npc.Visual()->dcast_PKinematicsAnimated();
		if (animated)
		{
			const MotionID wanted = death_stumble::pinned_private_wounded_motion(*animated, name);
			if (wanted.valid() && animated->ID_Cycle_Safe(name) == wanted)
				return wanted;
		}
	}
#else
	(void)npc;
	(void)name;
#endif
	return MotionID();
}
}

LPCSTR painter_wounded_crawl_check(CScriptGameObject* self, float travel)
{
	using namespace painter_wounded;
	auto* npc = wound_stalker(self);
	if (!npc)
		return "not_single_player_stalker";
	if (!npc->Local() || !npc->g_Alive() || npc->getDestroy())
		return "unavailable_stalker";
	if (!npc->wounded())
		return "not_engine_wounded";
	if (npc->use_simplified_visual())
		return "simplified_visual";
	if (npc->critically_wounded() || npc->movement().current_params().cover())
		return "critical_or_cover";
	if (npc->animation().global_selector())
		return "global_selector";
	if (!travel_distance(travel))
		return "invalid_distance";
	auto* player = Actor();
	if (!player || !player->g_Alive() || player->getDestroy() ||
		!_valid(npc->Position()) || !_valid(player->Position()))
		return "invalid_player_or_pose";
	if (player->Position().distance_to_sqr(npc->Position()) > 25.f * 25.f)
		return "out_of_range";
	Fvector forward, side;
	if (!world_direction(*npc, forward, side))
		return "invalid_heading";
	if (travel != 0.f)
	{
		Fvector away = Fvector().sub(npc->Position(), player->Position());
		away.y = 0.f;
		if (!heading_away(away.dotproduct(forward) * (travel < 0.f ? -1.f : 1.f), away.magnitude()))
			return "toward_player";
	}

	CObjectSpace& space = Level().ObjectSpace;
	CDB::COLLIDER floor_query;
	floor_query.ray_options(CDB::OPT_CULL);
	float low, high;
	switch (stable_floor(travel, [&](float x, float z, float& height)
	{
		Fvector point = npc->Position();
		point.mad(side, x).mad(forward, z);
		return level_support(space, floor_query, point, height);
	}, low, high))
	{
	case GroundCheck::missing_floor: return "missing_floor";
	case GroundCheck::unsafe_floor: return "unsafe_floor";
	case GroundCheck::steep_floor: return "steep_floor";
	case GroundCheck::floor_height: return "floor_height";
	case GroundCheck::uneven_floor: return "uneven_floor";
	case GroundCheck::ready: break;
	}

	const Footprint area = footprint(travel);
	const float bottom = std::max(low + .035f, high + .025f);
	Fobb shape;
	shape.m_rotate.i = side;
	shape.m_rotate.j.set(0.f, 1.f, 0.f);
	shape.m_rotate.k = forward;
	shape.m_halfsize.set(area.width, .5f * (ceiling - bottom), .5f * (area.last - area.first));
	shape.m_translate = npc->Position();
	shape.m_translate.y += .5f * (ceiling + bottom);
	shape.m_translate.mad(forward, .5f * (area.first + area.last));
	return corridor_blocker(space, *npc, shape);
}

bool painter_wounded_can_crawl(CScriptGameObject* self, float travel)
{
	return painter_wounded_crawl_check(self, travel) == nullptr;
}
int painter_wounded_head_side(CScriptGameObject* self, CScriptGameObject* target)
{
	auto* npc = wound_stalker(self);
	auto* player = target ? smart_cast<CActor*>(&target->object()) : nullptr;
	if (!npc || !player || player != Actor() || !player->g_Alive() || player->getDestroy() || !wound_eligible(*npc))
		return 0;
	Fvector head, eyes, right, forward, side;
	if (!world_direction(*npc, forward, side) || !gaze_bones(*npc, head, &right) ||
		!gaze_bones(*player, eyes) || head.y - npc->Position().y > 1.18f)
		return 0;
	if (right.dotproduct(side) < 0.f)
		side.invert();
	Fvector towards = Fvector().sub(eyes, head);
	const int result = painter_wounded::head_side(towards.dotproduct(forward), towards.dotproduct(side), towards.y);
	if (result == 0)
		return 0;
	const float distance = towards.magnitude();
	towards.mul(1.f / distance);
	collide::rq_result hit;
	const auto objects = static_cast<collide::rq_target>(collide::rqtBoth | collide::rqtObstacle);
	return !Level().ObjectSpace.RayPick(head, towards, distance, objects, hit, npc) || hit.O == player ? result : 0;
}

bool painter_wounded_has_clip(CScriptGameObject* self, LPCSTR name)
{
	auto* npc = wound_stalker(self);
	return npc && npc->Local() && npc->g_Alive() && !npc->getDestroy() && wound_private_clip(*npc, name).valid();
}

bool painter_wounded_stop_clip(CScriptGameObject* self, LPCSTR name)
{
	auto* npc = wound_stalker(self);
	if (!npc || npc->getDestroy() || !npc->Local())
		return false;
	const MotionID wanted = wound_private_clip(*npc, name);
	auto& animation = npc->animation();
	const auto& queue = animation.script_animations();
	if (!wanted.valid() || queue.empty() || queue.front().animation() != wanted)
		return false;
	const CBlend* active = animation.script().blend();
	const bool owns_active = animation.script().animation() == wanted && active &&
		active->motionID == wanted && active->CallbackParam == npc;
	struct Cancel : IterateBlendsCallback
	{
		const CBlend& active;
		float time;
		Cancel(const CBlend& source) : active(source), time(source.timeCurrent) {}
		void operator()(CBlend& blend) override
		{
			if (&blend == &active || (blend.motionID == active.motionID && blend.channel == active.channel &&
				!blend.Callback && !blend.CallbackParam && _abs(blend.timeCurrent - time) < .05f))
			{
				blend.stop_at_end_callback = FALSE;
				blend.Callback = nullptr;
				blend.CallbackParam = nullptr;
				blend.set_falloff_state();
			}
		}
	};
	if (owns_active)
	{
		if (auto* movement = npc->animation_movement(); movement && movement->ControlBlend() == active)
			npc->destroy_anim_mov_ctrl();
		Cancel cancel(*active);
		npc->Visual()->dcast_PKinematicsAnimated()->LL_IterateBlends(cancel);
	}
	animation.pop_script_animation();
	return true;
}


bool painter_wounded_track_player(CScriptGameObject* self, CScriptGameObject* actor, int side)
{
	auto* npc = wound_stalker(self);
	auto* visual = npc ? npc->Visual() : nullptr;
	auto* skeleton = visual ? visual->dcast_PKinematics() : nullptr;
	if (!skeleton)
		return false;
	if (side == 0 || !actor || !wound_eligible(*npc))
	{
		painter_wounded::release_tracking_target(*skeleton);
		return false;
	}
	auto& animation = npc->animation();
	const MotionID motion = animation.script().animation();
	const CBlend* blend = animation.script().blend();
	auto* animated = visual->dcast_PKinematicsAnimated();
	painter_wounded::GuardPhase phase;
	if (!animated || !blend || blend->CallbackParam != npc ||
		!painter_wounded::tracking_phase(*animated, motion, side, phase))
		return false;
	if (painter_wounded_head_side(self, actor) == 0)
	{
		painter_wounded::release_tracking_target(*skeleton);
		return false;
	}
	Fvector head;
	Fmatrix inverse;
	if (!gaze_bones(actor->object(), head) || !inverse.invert_b(npc->XFORM()))
		return false;
	inverse.transform_tiny(head);
	return painter_wounded::set_tracking_target(*skeleton, *blend, motion, head, side, phase);
}
