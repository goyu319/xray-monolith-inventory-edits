#pragma once

#include "interactive_motion.h"
#include "DeathStumblePolicy.h"
#include "PainterDeathStumblePlants.h"
#include <memory>
struct DeathStumbleEntryPose;
struct SHit;
#include "../Include/xrRender/Kinematics.h"
class imotion_position;
enum motion_history_state;

class imotion_position :
	public interactive_motion
{
private:
	struct tracks_update : public IUpdateTracksCallback
	{
		tracks_update(): motion(0), update(false)
		{
		}

		virtual bool operator ()(float dt, IKinematicsAnimated& k);
		imotion_position* motion;
		bool update;
	} update_callback;

	std::unique_ptr<DeathStumbleEntryPose> m_stumble_entry;
	float m_stumble_entry_start = 0.f;
	float time_to_end;
	UpdateCallback saved_visual_callback;
	CBlend* blend;
	bool shell_motion_has_history;
	death_stumble::Plan m_stumble_plan{death_stumble::Route::existing};
	float m_stumble_age = 0.f;
	float m_stumble_next_support_probe = 0.f;
	u16 m_stumble_feet[2]{BI_NONE, BI_NONE};
	u16 m_stumble_toes[2]{BI_NONE, BI_NONE};
	const death_stumble::StumblePlantTrack* m_stumble_plants = nullptr;
	float m_stumble_playback_rate = 1.f;
	MotionID m_stumble_overlay;
	float m_stumble_overlay_weight = 0.f;
	bool m_stumble_counted = false;
	bool m_stumble_normal_exit = false;
	struct
	{
		Fvector origin{};
		Fvector direction{};
		float force = 0.f;
		u16 bone = BI_NONE;
		unsigned type = 0;
	} m_stumble_impulse;
	void prepare_stumble_release(IKinematicsAnimated&);
	bool stumble_lost_support(float age);
	void finish_death_stumble(IKinematicsAnimated&);
public:
	imotion_position();
	~imotion_position() override;
	void set_death_stumble_entry(std::unique_ptr<DeathStumbleEntryPose>);
	static unsigned active_death_stumbles();
	void configure_death_stumble(const death_stumble::Plan&, const death_stumble::StumblePlantTrack*, float, MotionID, float);
	void retain_stumble_impulse(const SHit&);
	void leave_death_stumble();
private:
	typedef interactive_motion inherited;
	virtual void move_update();
	float motion_collide(float dt, IKinematicsAnimated& k);
	void collide_not_move(IKinematicsAnimated& KA);
	void force_calculate_bones(IKinematicsAnimated& KA);
	float advance_animation(float dt, IKinematicsAnimated& k);
	float collide_animation(float dt, IKinematicsAnimated& k);
	float move(float dt, IKinematicsAnimated& k);
	void disable_update(bool v);

	virtual void collide()
	{
	};
	virtual void state_end();
	virtual void state_start();

	static void _BCL rootbone_callback(CBoneInstance* BI);

	void init_bones();
	void deinit_bones();
	void set_root_callback();
	void remove_root_callback();

	void interactive_motion_diagnostic(LPCSTR message);
};
