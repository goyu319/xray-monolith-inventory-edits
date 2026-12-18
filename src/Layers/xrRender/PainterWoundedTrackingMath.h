#pragma once

#include <algorithm>
#include <cmath>

namespace painter_wounded
{
inline float unit_ease(float value)
{
	const float t = std::clamp(value, 0.f, 1.f);
	return t * t * (3.f - 2.f * t);
}

inline Fvector normalized(Fvector value)
{
	const float length = value.magnitude();
	return length > 1.e-5f ? value.mul(1.f / length) : Fvector().set(0.f, 0.f, 0.f);
}

inline Fvector perpendicular(const Fvector& direction, const Fvector& axis)
{
	return Fvector(direction).mad(axis, -direction.dotproduct(axis));
}

inline bool direction_basis(const Fvector& front, const Fvector& up_hint, Fmatrix& output)
{
	const Fvector z = normalized(front);
	const Fvector x = normalized(perpendicular(up_hint, z));
	if (z.square_magnitude() < .90f || x.square_magnitude() < .90f)
		return false;
	const Fvector y = Fvector().crossproduct(z, x);
	output.set(x, y, z, Fvector().set(0.f, 0.f, 0.f));
	return _valid(output);
}

inline bool orient(Fmatrix& transform, const Fmatrix& goal, float weight, float limit, bool secure_roll = false)
{
	if (!_valid(transform) || !_valid(goal) || weight <= 0.f)
		return false;
	Fquaternion a, b, result;
	a.set(transform).normalize();
	b.set(goal).normalize();
	const float cosine = std::clamp(std::abs(a.x*b.x + a.y*b.y + a.z*b.z + a.w*b.w), 0.f, 1.f);
	if (cosine >= .9999999f)
		return false;
	// Near a half turn either shortest arc might win. Ease back toward
	// authored wrist roll on both sides of that seam.
	if (secure_roll)
		weight *= unit_ease(cosine / .19f);
	const float angle = 2.f * std::acos(cosine);
	result.slerp(a, b, std::min(weight, limit / angle)).normalize();
	const Fvector at = transform.c;
	transform.mk_xform(result, at);
	return true;
}

inline Fvector guard_digits(const Fvector& threat, int side)
{
	const Fvector up{0.f, 1.f, 0.f};
	return Fvector().crossproduct(up, threat).mul(side < 0 ? 1.f : -1.f);
}

inline Fvector guard_wrist_point(const Fmatrix& head, const Fvector& threat, int side)
{
	const Fvector horizontal = normalized(Fvector().set(threat.x, 0.f, threat.z));
	const Fvector across = normalized(guard_digits(threat, side));
	// Bone-local eye midpoint from the native bind, then the authored
	// guard's offsets in front of and across the eye line.
	Fvector eyes = Fvector(head.c).mad(head.i, .076945f).mad(head.j, -.000505f).mad(head.k, .077478f);
	return eyes.mad(horizontal, .128f).mad(across, .087f).mad(Fvector().set(0.f, 1.f, 0.f), .006f);
}

inline bool carry_rotation(Fmatrix& pose, Fvector previous, Fvector next)
{
	previous = normalized(previous);
	next = normalized(next);
	if (previous.square_magnitude() < .90f || next.square_magnitude() < .90f)
		return false;
	const float dot = std::clamp(previous.dotproduct(next), -1.f, 1.f);
	if (dot < -.96f)
		return false;
	if (dot > .999999f)
		return true;
	// Engine quaternions produce clockwise rotation in the matrix convention.
	const Fvector axis = Fvector().crossproduct(next, previous);
	Fquaternion rotation;
	rotation.set(1.f + dot, axis.x, axis.y, axis.z).normalize();
	Fmatrix delta, original = pose;
	delta.rotation(rotation);
	pose.mul_43(delta, original);
	pose.c = original.c;
	return _valid(pose);
}

struct ArmSolution
{
	Fvector elbow;
	Fvector wrist;
};

inline bool solve_guard_arm(const Fvector& shoulder, const Fvector& elbow, const Fvector& wrist,
	const Fvector& target, const Fvector& outside, float weight, ArmSolution& result)
{
	if (!_valid(shoulder) || !_valid(elbow) || !_valid(wrist) || !_valid(target) ||
		!_valid(outside) || !std::isfinite(weight) || weight < 0.f || weight > 1.f)
		return false;
	const float upper = shoulder.distance_to(elbow), lower = elbow.distance_to(wrist);
	if (upper < .15f || upper > .47f || lower < .12f || lower > .42f)
		return false;
	if (weight == 0.f)
	{
		result = {elbow, wrist};
		return true;
	}
	Fvector reach = Fvector().sub(target, wrist);
	const float target_distance = reach.magnitude();
	if (target_distance > .44f)
		reach.mul(.44f / target_distance);
	Fvector hand = Fvector(wrist).mad(reach, weight);
	Fvector axis = Fvector().sub(hand, shoulder);
	const float hand_distance = axis.magnitude();
	if (hand_distance < .045f)
		return false;
	axis.mul(1.f / hand_distance);
	const float sum = upper * upper + lower * lower;
	const float spread = 2.f * upper * lower * .258819045f; // cosine of 75 degrees
	const float minimum = std::sqrt(sum - spread), maximum = std::sqrt(sum + spread);
	const float authored_length = shoulder.distance_to(wrist);
	const float authored_min = std::min(authored_length, minimum), authored_max = std::max(authored_length, maximum);
	const float length = std::clamp(hand_distance, authored_min + weight * (minimum - authored_min),
		authored_max + weight * (maximum - authored_max));
	const float along = (upper * upper - lower * lower + length * length) / (2.f * length);
	const float height = std::sqrt(std::max(0.f, upper * upper - along * along));
	const Fvector center = Fvector(shoulder).mad(axis, along);
	const Fvector wrist_position = Fvector(shoulder).mad(axis, length);
	Fvector current = normalized(perpendicular(Fvector().sub(elbow, shoulder), axis));
	const Fvector projected_up = perpendicular(Fvector().set(0.f, 1.f, 0.f), axis);
	const Fvector pole_up = normalized(projected_up);
	Fvector pole_side = normalized(Fvector().crossproduct(axis, pole_up));
	if (pole_side.dotproduct(outside) < 0.f)
		pole_side.invert();
	Fvector raised = normalized(perpendicular(outside, axis));
	const float vertical_span = height * projected_up.magnitude();
	if (vertical_span > .005f)
	{
		const float wrist_level = wrist_position.y - center.y;
		const float low = std::clamp((wrist_level - .035f) / vertical_span, -1.f, 1.f);
		const float high = std::clamp((wrist_level + .035f) / vertical_span, -1.f, 1.f);
		const float vertical = std::clamp(.42f, low, high);
		const float lateral = std::sqrt(std::max(0.f, 1.f - vertical * vertical));
		raised = Fvector(pole_up).mul(vertical).mad(pole_side, lateral);
	}
	if (raised.square_magnitude() < .90f)
		raised = current;
	if (current.square_magnitude() < .90f)
		current = raised;
	Fvector pole = normalized(Fvector().lerp(current, raised, weight));
	if (pole.square_magnitude() < .90f)
		return false;
	result.elbow = Fvector(center).mad(pole, height);
	result.wrist = wrist_position;
	return _valid(result.elbow) && _valid(result.wrist);
}
}
