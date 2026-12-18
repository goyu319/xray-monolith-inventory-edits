#pragma once

#include <algorithm>
#include <cmath>

namespace painter_wounded
{
constexpr float half_width = .58f;
constexpr float rear = -.86f;
constexpr float front = 1.08f;
constexpr float ceiling = .92f;
constexpr float floor_tolerance = .075f;

inline bool travel_distance(float distance)
{
	return distance == 0.f || (std::isfinite(distance) && std::abs(distance) >= .30f && std::abs(distance) <= .50f);
}

inline bool heading_away(float forward_component, float horizontal_gap)
{
	return std::isfinite(forward_component) && std::isfinite(horizontal_gap) &&
		horizontal_gap > .30f && forward_component >= .28f * horizontal_gap;
}

inline bool sphere_intersects_box(float x, float y, float z, float rx, float ry, float rz, float radius)
{
	const float dx = std::max(0.f, std::abs(x) - rx);
	const float dy = std::max(0.f, std::abs(y) - ry);
	const float dz = std::max(0.f, std::abs(z) - rz);
	return dx * dx + dy * dy + dz * dz <= radius * radius;
}

inline int head_side(float ahead, float right, float rise)
{
	if (!std::isfinite(ahead) || !std::isfinite(right) || !std::isfinite(rise))
		return 0;
	const float horizontal = std::hypot(ahead, right);
	const float gap = std::hypot(horizontal, rise);
	if (gap < .35f || gap > 2.30f || horizontal < .12f ||
		ahead < -.08716f * horizontal || rise < -.25f || rise > horizontal * 5.5f)
		return 0;
	return right < -.12f ? -1 : 1;
}

enum class GroundCheck
{
	ready,
	missing_floor,
	unsafe_floor,
	steep_floor,
	floor_height,
	uneven_floor,
};

struct Footprint
{
	float width;
	float first;
	float last;
};

inline Footprint footprint(float travel)
{
	// The low part of the stationary drop stays inside this volume. The
	// travelling clip still checks the original swept body clearance.
	if (travel == 0.f)
		return {.54f, -.68f, .93f};
	return {half_width, rear + std::min(travel, 0.f), front + std::max(travel, 0.f)};
}

struct SupportPoint
{
	float x;
	float z;
};

template<class SupportAt>
GroundCheck stable_floor(float travel, SupportAt support_at, float& lowest, float& highest)
{
	lowest = floor_tolerance;
	highest = -floor_tolerance;
	const auto probe = [&](float x, float z)
	{
		float height = 0.f;
		const auto result = support_at(x, z, height);
		if (result != GroundCheck::ready)
			return result;
		if (!std::isfinite(height) || std::abs(height) > floor_tolerance)
			return GroundCheck::floor_height;
		lowest = std::min(lowest, height);
		highest = std::max(highest, height);
		return GroundCheck::ready;
	};
	if (travel == 0.f)
	{
		// The drop keeps its world position. Test the root and the planted
		// boots, knees and palms instead of ground beneath the empty corners.
		for (float side : {-1.f, 1.f})
			for (const auto& contact : {SupportPoint{.19f, -.59f},
				SupportPoint{.14f, .05f}, SupportPoint{.30f, .70f}})
			{
				const auto result = probe(side * contact.x, contact.z);
				if (result != GroundCheck::ready)
					return result;
			}
		const auto result = probe(0.f, 0.f);
		if (result != GroundCheck::ready)
			return result;
	}
	else
	{
		const Footprint area = footprint(travel);
		const float reach = area.last - area.first;
		const unsigned row_count = static_cast<unsigned>(std::ceil(reach / .18f));
		for (unsigned row = 0; row <= row_count; ++row)
		{
			const float z = area.first + reach * float(row) / float(row_count);
			for (float x : {-.48f, 0.f, .48f})
			{
				const auto result = probe(x, z);
				if (result != GroundCheck::ready)
					return result;
			}
		}
	}
	return highest - lowest <= .10f ? GroundCheck::ready : GroundCheck::uneven_floor;
}
}
