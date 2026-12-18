#include "../Include/xrRender/PainterDeathStumbleAnimation.h"

namespace
{
bool stumble_floor(const Fvector& ankle, float below, CPhysicsShellHolder& owner)
{
	Fvector start = ankle;
	start.y += .18f;
	const Fvector down{0.f, -1.f, 0.f};
	collide::rq_result ground;
	return Level().ObjectSpace.RayPick(start, down, .18f + below, collide::rqtStatic, ground, &owner);
}
}

bool imotion_position::stumble_lost_support(float age)
{
	if (age < m_stumble_next_support_probe || !g_pGameLevel)
		return false;
	m_stumble_next_support_probe = age + .055f;
	auto* owner = static_cast<CPhysicsShellHolder*>(shell->get_ElementByStoreOrder(0)->PhysicsRefObject());
	IKinematics* K = shell->PKinematics();
	if (!owner || !K)
		return true;

	if (blend)
	{
		const float until_release = float(m_stumble_plan.selected_ms) * .001f - age;
		const auto* plant = death_stumble::next_plant(m_stumble_plants, blend->timeCurrent,
			blend->speed, until_release);
		auto* visual = owner->Visual();
		auto* animated = visual ? visual->dcast_PKinematicsAnimated() : nullptr;
		if (plant && plant->foot < 2 && animated && smart_cast<IKinematics*>(animated) == K)
		{
			const u16 foot = m_stumble_feet[plant->foot];
			Fvector landing;
			if (foot < K->LL_BoneCount() && K->LL_GetBoneVisible(foot) &&
				death_stumble::predict_foot(*animated, *blend, foot, plant->time, angle, landing))
			{
				owner->XFORM().transform_tiny(landing);
				if (_valid(landing) && !stumble_floor(landing, .34f, *owner))
				{
					const u16 toe = m_stumble_toes[plant->foot];
					Fvector front;
					if (toe >= K->LL_BoneCount() || !K->LL_GetBoneVisible(toe) ||
						!death_stumble::predict_foot(*animated, *blend, toe, plant->time, angle, front))
						return true;
					owner->XFORM().transform_tiny(front);
					if (!_valid(front) || !stumble_floor(front, .34f, *owner))
						return true;
				}
			}
		}
	}

	for (const u16 bone : m_stumble_feet)
	{
		if (bone == BI_NONE || bone >= K->LL_BoneCount() || !K->LL_GetBoneVisible(bone))
			continue;
		Fvector point = K->LL_GetTransform(bone).c;
		owner->XFORM().transform_tiny(point);
		if (!_valid(point))
			return true;
		if (stumble_floor(point, .54f, *owner))
			return false;
	}
	return true;
}
