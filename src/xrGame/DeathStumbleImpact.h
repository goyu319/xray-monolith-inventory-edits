#pragma once

#include <algorithm>
#include <cmath>

namespace death_stumble
{
struct ImpactResponse
{
	float severity;
	float playback_rate;
};

inline ImpactResponse impact_response(float delivered_damage, float physical_impulse)
{
	// These are game health and impulse units on the received hit. Unknown
	// input contributes a neutral value so it cannot distort the other term.
	const float damage = std::isfinite(delivered_damage) && delivered_damage >= 0.f ?
		std::clamp((delivered_damage - .12f) / .88f, 0.f, 1.f) : .5f;
	const float impulse = std::isfinite(physical_impulse) && physical_impulse >= 0.f ?
		std::clamp((physical_impulse - 8.f) / 57.f, 0.f, 1.f) : .5f;
	const float severity = .55f * damage + .45f * impulse;
	const float rate = severity < .5f ? .88f + .24f * severity : 1.f + .44f * (severity - .5f);
	return {severity, rate};
}

inline unsigned impact_selected_ms(unsigned first, unsigned selected, unsigned deadline, ImpactResponse response)
{
	if (first >= deadline || !std::isfinite(response.severity))
		return selected;
	selected = std::clamp(selected, first, deadline);
	const double bias = (std::clamp(double(response.severity), 0., 1.) - .5) * .36;
	if (bias >= 0.)
		return selected - static_cast<unsigned>(std::lround((selected - first) * bias));
	return selected + static_cast<unsigned>(std::lround((deadline - selected) * -bias));
}
}
