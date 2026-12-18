#pragma once

#include <algorithm>
#include <cmath>

namespace death_stumble
{
constexpr float entry_blend_seconds = .12f;

inline float entry_blend_weight(float elapsed)
{
	if (!std::isfinite(elapsed))
		return 1.f;
	const float t = std::clamp(elapsed / entry_blend_seconds, 0.f, 1.f);
	return t * t * (3.f - 2.f * t);
}
}
