#ifndef CHARACTER_PHYSICS_SUPPORT
#define CHARACTER_PHYSICS_SUPPORT

#include "../build_config_defines.h"
#include "alife_space.h"
#include "PHSkeleton.h"
#include "Entity_Alive.h"
#include "PHSoundPlayer.h"
#include "Phdestroyable.h"
#include "character_hit_animations.h"
#include "death_anims.h"
#include "character_shell_control.h"
#include "animation_utils.h"
#ifdef PAINTER_ACTIVE_RAGDOLL_NATIVE
#include "active_ragdoll_controller.h"
#endif
#include <memory>
#include <atomic> // bodypass
#include <vector> // bodypass
namespace gfy_live { class AssetPreparation; }
struct PainterVoxelLiveOwner;
struct PainterFragmentSource;
class CPhysicsShell;
struct PHFittedBone; // bodypass
class CPHMovementControl;
class CIKLimbsController;
class interactive_motion;
class interactive_animation;
class physics_shell_animated;
class CODEGeom;
class CPhysicsElement;
class activating_character_delay;

class CCharacterPhysicsSupport :
	public CPHSkeleton,
	public CPHDestroyable
{
public:
	enum EType
	{
		etActor,
		etStalker,
		etBitting
	};

	enum EState
	{
		esDead,
		esAlive,
		esRemoved
	};

private:
	EType m_eType;
	EState m_eState;
	Flags8 m_flags;

	enum Fags
	{
		fl_death_anim_on =1 << 0,
		fl_skeleton_in_shell =1 << 1,
		fl_specific_bonce_demager =1 << 2,
		fl_block_hit =1 << 3,
		fl_use_hit_anims =1 << 4
	};

	struct animation_movement_state
	{
		bool active;
		bool character_exist;

		void init()
		{
			active = false;
			character_exist = false;
		}

		animation_movement_state() { init(); }
	} anim_mov_state;

	CEntityAlive& m_EntityAlife;
	Fmatrix& mXFORM;
	CPhysicsShell*& m_pPhysicsShell;
	CPhysicsShell* m_physics_skeleton;
	CPHMovementControl* m_PhysicMovementControl;
	CPHSoundPlayer m_ph_sound_player;
	CIKLimbsController* m_ik_controller;
	ICollisionHitCallback* m_collision_hit_callback;
	character_hit_animation_controller m_hit_animations;
	death_anims m_death_anims;
	float m_BonceDamageFactor;
	interactive_motion* m_interactive_motion;
	bool m_death_stumble_owned = false;
	character_shell_control m_character_shell_control;
#ifdef PAINTER_ACTIVE_RAGDOLL_NATIVE
	CActiveRagdollController m_active_ragdoll_controller;
#endif
	interactive_animation* m_interactive_animation;
	physics_shell_animated* m_physics_shell_animated;
	activating_character_delay* m_collision_activating_delay;
	xr_vector<CODEGeom*> m_weapon_geoms;
	xr_vector<anim_bone_fix*> m_weapon_bone_fixes;
	CPhysicsElement* m_weapon_attach_bone;
	std::shared_ptr<PainterVoxelLiveOwner> m_painter_voxel_live;
    std::weak_ptr<gfy_live::AssetPreparation> m_painter_outfit_job;
    bool m_painter_waiting_slot=false;
    bool m_painter_voxel_bind_requested=false;
    bool m_painter_voxel_bind_failed=false;
    u32 m_painter_voxel_bind_retry_at=0;
    bool m_painter_voxel_bind_target=false; // the player's target (aimed at or shot): may load body data past the budget
    bool m_painter_voxel_queued=false;
    // R63 sever hold: the death shell waits frozen (bodies disabled, no death animation) for Painter's sever; see PainterHoldRelease.
    bool m_painter_hold=false;bool m_painter_hold_hit_valid=false;u32 m_painter_hold_started=0;SHit m_painter_hold_hit;Fvector m_painter_hold_velocity{0.f,0.f,0.f};
    void CapturePainterVoxelHit(const SHit& hit);
    void QueuePainterVoxelLive();
    unsigned WarmPainterVoxelShaders(IKinematics* k); // bind-time wound shader warm-up (main thread)
    void ApplyPainterVoxelLive();
    void CancelPainterVoxelLive();
	int m_painter_geometry_pending = -1;
	u64 m_painter_runtime_cookie = 0;
	u32 m_painter_runtime_state = 0;
	void ApplyPainterRuntimeGeometryProbe(u32 state);
	bool m_painter_geometry_installed = false;
	u32 m_painter_alive_reference_frames = 0;
	bool m_painter_alive_reference_has_previous = false;
	Fvector m_painter_alive_reference_previous_root;
	void ApplyPainterGeometryProbe();
	void CancelPainterGeometryProbe();
	CPhysicsShellHolder* m_active_item_obj;
	SHit m_sv_hit;
	std::unique_ptr<struct DeathStumbleEntryPose> m_death_stumble_entry_pose;
	std::unique_ptr<SHit> m_death_stumble_fatal_hit;
	u32 m_death_stumble_fatal_at = 0;
	u32 m_hit_valide_time;
	u32 m_physics_shell_animated_time_destroy;
public:
	EType Type()
	{
		return m_eType;
	}

private:
	EState STate()
	{
		return m_eState;
	}

	void SetState(EState astate)
	{
		m_eState = astate;
	}

	IC bool isDead()
	{
		return m_eState == esDead;
	}

	IC bool isAlive()
	{
		return !m_pPhysicsShell;
	}

protected:
	virtual void SpawnInitPhysics(CSE_Abstract* D);
	virtual CPhysicsShellHolder* PPhysicsShellHolder() { return m_EntityAlife.PhysicsShellHolder(); }

	virtual bool CanRemoveObject();
public:
	IC CPHMovementControl* movement() { return m_PhysicMovementControl; }
	IC const CPHMovementControl* movement() const { return m_PhysicMovementControl; }
	IC CPHSoundPlayer* ph_sound_player() { return &m_ph_sound_player; }
	IC CIKLimbsController* ik_controller() { return m_ik_controller; }
	CPhysicsShell* physics_shell() { return m_pPhysicsShell; }
	bool interactive_motion();
	bool PainterOwnsDeathStumble() const { return m_death_stumble_owned; }
	bool can_drop_active_weapon();
	bool QueuePainterGeometryProbe(u32 mode);
	bool QueuePainterRuntimeGeometryProbe(u32 state);
    bool BindPainterVoxelLive(bool target=false);
    bool BindExistingBurnReceiver();
    bool PrimePainterBurnGeometry(u64 spawn_cookie);
    bool UnbindPainterVoxelLive();
    void ApplyPainterPieceContinuation();
    int PainterVoxelLiveState()const{return m_painter_voxel_live?2:m_painter_voxel_bind_requested?1:m_painter_voxel_bind_failed?-1:0;}
    bool PainterVoxelHandlesBone(u16 bone) const;
	bool PainterCanSwapFittedShell(CPhysicsShell* expected) const;
	// R63 sever hold (PainterVoxelLive_impl.h): KillHit asks PainterSeverHoldWanted; the frozen death shell starts with its kept velocity
	// and fatal impulse in PainterHoldRelease (hit_shell: the severed piece holding the hit bone, else the stump/corpse shell).
	bool PainterSeverHoldWanted(const SHit& H);
	bool PainterHoldActive() const { return m_painter_hold; }
	const SHit* PainterHoldHit() const { return m_painter_hold_hit_valid ? &m_painter_hold_hit : nullptr; }
	void PainterHoldRelease(const char* why, CPhysicsShell* hit_shell = nullptr);
	void PainterSwapFittedShell(CPhysicsShell* prepared,CPhysicsShell* expected,u64 visible_bones);
	// bodypass: the body's own flesh after a separation - the fitted boxes the shell `shell` was built from - for the bullet thread
	// (PainterFleshOnRay: 0 no rule, 1 flesh in the struck shape or undecided, 2 none). Two slots: the one not published is
	// written, then published; the one published before stays untouched until the next swap.
	void PainterSetFlesh(const std::vector<PHFittedBone>& flesh, CPhysicsShell* shell, const std::vector<PHFittedBone>* gear = nullptr); // gearbody: + merged gear boxes
	int PainterFleshOnRay(const Fvector& start, const Fvector& dir, float range, u16 bone);
	std::vector<PHFittedBone> m_painter_flesh[2];
	std::atomic<const std::vector<PHFittedBone>*> m_painter_flesh_list{nullptr};
	std::atomic<CPhysicsShell*> m_painter_flesh_shell{nullptr};
	// Grenade gore: craters facing an explosion at `blast_world` (effect = the engine's occlusion-aware explosion effect).
	void PainterVoxelBlast(const Fvector& blast_world,float effect,LPCSTR section,u16 initiator,
        const PainterFragmentSource* fragment_source=nullptr);
	void PainterReleaseWeaponCollision();
	bool QueuePainterAliveReference();
	void SetRemoved();
	bool IsRemoved() { return m_eState == esRemoved; }
	bool IsSpecificDamager() { return !!m_flags.test(fl_specific_bonce_demager); }
	float BonceDamageFactor() { return m_BonceDamageFactor; }
	void set_movement_position(const Fvector& pos);
	void ForceTransform(const Fmatrix& m);
	void set_use_hit_anims(bool v) { m_flags.set(fl_use_hit_anims, (BOOL)v); }
	bool is_hit_anim_playing() const { return m_hit_animations.is_hit_anim_playing(); }
	//////////////////base hierarchi methods///////////////////////////////////////////////////
	void CreateCharacterSafe();
	void CreateCharacter();
	bool CollisionCorrectObjPos();

	void in_UpdateCL();
	void UpdatePainterAliveReference(); // regular stalker client update only
	void in_shedule_Update(u32 DT);
	void in_NetSpawn(CSE_Abstract* e);
	void in_NetDestroy();
	void destroy_imotion();
	void in_NetRelcase(CObject* O);
	void in_Init();
	void in_Load(LPCSTR section);
	void in_Hit(SHit& H, bool is_killing = false);
	void in_NetSave(NET_Packet& P);
	void in_ChangeVisual();
	void RecreateSkeleton(); // upstream 2026.11: rebuild the physics shell after bone visibility changes
	void in_Die(bool hit = true);
	void on_create_anim_mov_ctrl();
	void on_destroy_anim_mov_ctrl();
	void PHGetLinearVell(Fvector& velocity);
	ICollisionHitCallback* get_collision_hit_callback();
	void set_collision_hit_callback(ICollisionHitCallback* cc);
	void run_interactive(CBlend* B);
	void update_interactive_anims();
	IC physics_shell_animated* animation_collision() { return m_physics_shell_animated; }
	IC const physics_shell_animated* animation_collision() const { return m_physics_shell_animated; }
	void create_animation_collision();
	void destroy_animation_collision();
	u16 PHGetSyncItemsNumber();
	CPHSynchronize* PHGetSyncItem(u16 item);
private:
	void update_animation_collision();
public:
	//		void							on_active_weapon_shell_activate();
	bool has_shell_collision_place(const CPhysicsShellHolder* obj) const;
	virtual void on_child_shell_activate(CPhysicsShellHolder* obj);
	void on_child_leave(CPhysicsShellHolder* obj);
	/////////////////////////////////////////////////////////////////
	CCharacterPhysicsSupport& operator =(CCharacterPhysicsSupport& /**asup/**/)
	{
		R_ASSERT2(false, "Can not assign it");
	}

	CCharacterPhysicsSupport(EType atype, CEntityAlive* aentity);
	virtual ~CCharacterPhysicsSupport();
private:
	void CreateSkeleton(CPhysicsShell* & pShell);

	void ActivateShell(CObject* who);
	void CreateShell(CObject* who, Fvector& dp, Fvector& velocity);
	void AddActiveWeaponCollision();
	void AddAllAttachmentsCollision();
	void RemoveAllAttachmentsCollision();
	void RemoveActiveWeaponCollision(bool give_pose = true);
	void bone_chain_disable(u16 bone, u16 r_bone, IKinematics& K);
	void bone_fix_clear();
	void EndActivateFreeShell(CObject* who, const Fvector& inital_entity_position, const Fvector& dp,
	                          const Fvector& velocity);
	void KillHit(SHit& H);
	static void DeathAnimCallback(CBlend* B);
	void CreateIKController();
	void DestroyIKController();
	bool CollisionCorrectObjPos(const Fvector& start_from, bool character_create = false);
	bool CollisionCorrectObjPosStaticOnly(const Fvector& start_from);
	bool CollisionCorrectObjPosImpl(const Fvector& start_from, bool character_create, bool static_only);

	IC void UpdateDeathAnims();
	IC bool DoCharacterShellCollide();
	void UpdateCollisionActivatingDellay();
	void SpawnCharacterCreate();
};
#endif  //CHARACTER_PHYSICS_SUPPORT
