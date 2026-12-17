#ifndef _RENDER_H_
#define _RENDER_H_

#include "../xrCDB/frustum.h"
#include "../xrCDB/ISpatial.h"
#include "vis_common.h"
#include <memory>
namespace painter_burn {struct Delta;struct SourceFaces;}

//#include "IRenderDetailModel.h"

#include "../Include/xrAPI/xrAPI.h"
#include "../Include/xrRender/FactoryPtr.h"
#include "../Include/xrRender/BloodThermalStamp.h"
class IUIShader;
typedef FactoryPtr<IUIShader> wm_shader;
//#include "../Include/xrRender/WallMarkArray.h"

#ifdef _EDITOR
//. #error you cant include this file in borland
#endif
// refs
class ENGINE_API IRenderable;
//class ENGINE_API IRenderVisual;

//class ENGINE_API IBlender;
//class ENGINE_API CSkeletonWallmark;
//class ENGINE_API CKinematics;
struct ENGINE_API FSlideWindowItem;

// Igor
class IRenderVisual;
class IKinematics;
class CGameFont;
class CObject;
//class IRenderDetailModel;

#ifndef _EDITOR
extern const float fLightSmoothFactor;
#else
const float fLightSmoothFactor = 4.f;
#endif
//////////////////////////////////////////////////////////////////////////
// definition (Dynamic Light)
class ENGINE_API IRender_Light:
	public xr_resource,
	public ISpatialOwner
{
public:
	enum LT
	{
		DIRECT = 0,
		POINT = 1,
		SPOT = 2,
		OMNIPART = 3,
		REFLECTED = 4,
	};

public:
	virtual void set_type(LT type) = 0;
	virtual LT get_type() = 0;
	virtual void set_active(bool) = 0;
	virtual bool get_active() = 0;
	virtual void set_shadow(bool) = 0;
	virtual void set_volumetric(bool) = 0;
	virtual void set_volumetric_quality(float) = 0;
	virtual void set_volumetric_intensity(float) = 0;
	virtual void set_volumetric_distance(float) = 0;

	virtual void set_indirect(bool)
	{
	};
	virtual void set_position(const Fvector& P, const float eps = EPS) = 0;
	virtual const Fvector& get_position() const = 0;
	virtual void set_rotation(const Fvector& D, const Fvector& R, const float eps = EPS) = 0;
	virtual const Fvector& get_rotation() const = 0;
	virtual const Fvector& get_right() const = 0;
	virtual void set_cone(float angle) = 0;
	virtual const float& get_cone() const = 0;
	virtual void set_range(float R) = 0;
	virtual void set_virtual_size(float R) = 0;
	virtual void set_texture(LPCSTR name) = 0;
	virtual void set_color(const Fcolor& C) = 0;
	virtual void set_color(float r, float g, float b) = 0;
	virtual void set_hud_mode(bool b) = 0;
	virtual bool get_hud_mode() = 0;
	virtual void set_ortho(bool b) = 0;
	virtual bool get_ortho() = 0;
	virtual void set_is_playerlight(bool b) = 0;
	virtual vis_data& get_homdata() = 0;

	virtual void	set_occq_mode						(bool b)							= 0;
	virtual bool	get_occq_mode						()									= 0;

	virtual void	set_ignore_object					(CObject* O)						= 0;
	virtual CObject* get_ignore_object					()									= 0;
	
	virtual void	set_decor_object					(CObject* O, int index = 0)			= 0;
	virtual CObject* get_decor_object					(int index = 0)						= 0;

	virtual bool get_is_playerlight() = 0;
	virtual ~IRender_Light();
	virtual void destroy(bool deffered = true) = 0;
};

struct ENGINE_API resptrcode_light : public resptr_base<IRender_Light>
{
	void destroy() { if(p_){p_->destroy(); p_ = NULL;} }
};

typedef resptr_core<IRender_Light, resptrcode_light> ref_light;

//////////////////////////////////////////////////////////////////////////
// definition (Dynamic Glow)
class ENGINE_API IRender_Glow : public xr_resource
{
public:
	virtual void set_active(bool) = 0;
	virtual bool get_active() = 0;
	virtual void set_position(const Fvector& P, const float eps = EPS_L) = 0;
	virtual void set_direction(const Fvector& P) = 0;
	virtual void set_radius(float R) = 0;
	virtual void set_texture(LPCSTR name) = 0;
	virtual void set_color(const Fcolor& C) = 0;
	virtual void set_color(float r, float g, float b) = 0;
	virtual ~IRender_Glow();
};

struct ENGINE_API resptrcode_glow : public resptr_base<IRender_Glow>
{
	void destroy() { _set(NULL); }
};

typedef resptr_core<IRender_Glow, resptrcode_glow> ref_glow;

//////////////////////////////////////////////////////////////////////////
// definition (Per-object render-specific data)
class ENGINE_API IRender_ObjectSpecific
{
public:
	enum mode
	{
		TRACE_LIGHTS = (1 << 0),
		TRACE_SUN = (1 << 1),
		TRACE_HEMI = (1 << 2),
		TRACE_ALL = (TRACE_LIGHTS | TRACE_SUN | TRACE_HEMI),
	};

public:
	virtual void force_mode(u32 mode) = 0;
	virtual float get_luminocity() = 0;
	virtual float get_luminocity_hemi() = 0;
	virtual float* get_luminocity_hemi_cube() = 0;

	virtual ~IRender_ObjectSpecific()
	{
	};
};

//////////////////////////////////////////////////////////////////////////
// definition (Portal)
class ENGINE_API IRender_Portal
{
public:
	virtual ~IRender_Portal()
	{
	};
};

//////////////////////////////////////////////////////////////////////////
// definition (Sector)
class ENGINE_API IRender_Sector
{
public:
	virtual ~IRender_Sector()
	{
	};
};

//////////////////////////////////////////////////////////////////////////
// definition (Target)
class ENGINE_API IRender_Target
{
public:
	virtual void set_blur(float f) = 0;
	virtual void set_gray(float f) = 0;
	virtual void set_duality_h(float f) = 0;
	virtual void set_duality_v(float f) = 0;
	virtual void set_noise(float f) = 0;
	virtual void set_noise_scale(float f) = 0;
	virtual void set_noise_fps(float f) = 0;
	virtual void set_color_base(u32 f) = 0;
	virtual void set_color_gray(u32 f) = 0;
	//virtual void set_color_add (u32 f) = 0;
	virtual void set_color_add(const Fvector& f) = 0;
	virtual u32 get_width() = 0;
	virtual u32 get_height() = 0;
	virtual void set_cm_imfluence(float f) = 0;
	virtual void set_cm_interpolate(float f) = 0;
	virtual void set_cm_textures(const shared_str& tex0, const shared_str& tex1) = 0;

	virtual ~IRender_Target()
	{
	};
};

//////////////////////////////////////////////////////////////////////////
// definition (Renderer)
class ENGINE_API IDSGraphManager
{
public:
	enum EHudVisualRole : u8
	{
		hud_unknown,
		hud_hands,
		hud_primary_item,
		hud_offhand_item,
		hud_optic,
		hud_prop,
	};

	enum
	{
		fl_deffered,
		fl_forward,
		fl_wmarks,
		fl_normal,
		fl_shmap,
		fl_invisible,
		fl_hud,
		fl_cam,
		fl_max,
	};
	IRenderable* val_pObject = nullptr;
	bool val_bUI3D = false;
	float val_fCustomFOV = 0.f;

	void set_UI3D(bool value) { val_bUI3D = value; }
	bool get_UI3D() const { return val_bUI3D; }
	void set_CustomFOV(float value) { val_fCustomFOV = value; }
	float get_CustomFOV() const { return val_fCustomFOV; }
	bool i_mask[fl_max]{};//deffered,forward,wmarks,normal,shmap,val_invisible,val_hud,val_cam_attached
	EHudVisualRole val_hud_role = hud_unknown;
	u32 val_busTag = 0;
	void set_BusTag(u32 tag) { val_busTag = tag; }
	u32 get_BusTag() { return val_busTag; }

	virtual void add_Static(IRenderVisual* pVisual, CFrustum& frustum, u32 planes) = 0;
	virtual void add_Dynamic(IRenderVisual* piVisual, Fmatrix* xform) = 0;
	virtual void add_RenderableUI(IRenderable* object) = 0;

	virtual void set_Object(IRenderable* O = nullptr) = 0;
	IRenderable* get_Object() { return val_pObject; }

	virtual void set_HUD(bool V = false) { i_mask[fl_hud]=V; val_busTag = 0; }
	virtual bool get_HUD() { return i_mask[fl_hud]; }
	virtual void set_HUD_Role(EHudVisualRole role = hud_unknown) { val_hud_role = role; }
	virtual EHudVisualRole get_HUD_Role() { return val_hud_role; }

	// Anomaly
	virtual void set_CamAttached(bool V) { i_mask[fl_cam] = V; }
	virtual bool get_CamAttached() { return i_mask[fl_cam]; }

	virtual void set_Invisible(bool V = false) { i_mask[fl_invisible] = V; }

	virtual IDSGraphManager* dcast_IPortalTraverser() { return this; }
};

class ENGINE_API IRender_interface
{
public:
	enum
	{
		PHASE_NORMAL = 0,	// E[0]
		PHASE_SMAP = 1,	// E[1]
		PHASE_REFLECT = 2,
		//r1
		PHASE_POINT = 3,
		PHASE_SPOT = 4,
	};
	enum
	{
		MMSM_OFF = 0,
		MMSM_ON,
		MMSM_AUTO,
		MMSM_AUTODETECT
	};
	u32 phase = PHASE_NORMAL;
	BOOL b_loaded = FALSE;

	enum GenerationLevel
	{
		GENERATION_R1 = 81,
		GENERATION_DX81 = 81,
		GENERATION_R2 = 90,
		GENERATION_DX90 = 90,
		GENERATION_forcedword = u32(-1)
	};

	enum ScreenshotMode
	{
		SM_NORMAL = 0,
		// jpeg, name ignored
		SM_FOR_CUBEMAP = 1,
		// tga, name used as postfix
		SM_FOR_GAMESAVE = 2,
		// dds/dxt1,name used as full-path
		SM_FOR_LEVELMAP = 3,
		// tga, name used as postfix (level_name)
		SM_FOR_MPSENDING = 4,
		SM_forcedword = u32(-1)
	};

	enum RRT
	{
		rtPDA = 1,
		rtSVP,
	};

	enum DxEncoding
	{
		eDXE_A8R8G8B8 = 0,
		eDXE_DXT1 = 1,
		eDXE_DXT5 = 2,
		eDXE_BC7 = 3,
		eDXE_undefined = 4,
	};


public:
	// options
	// per thread: the spawn prefetch thread loads models while the main thread holds this up for HUD models
	static thread_local bool hud_loading;
	s32 m_MSAASample;

	BENCH_SEC_SCRAMBLEMEMBER1

	// data
	CFrustum ViewBase;
public:
	// feature level
    virtual bool PainterBurnPublish(std::shared_ptr<const painter_burn::Delta>){return false;}
    virtual void PainterBurnClock(u32){}
    virtual u32 PainterBurnEpoch() const{return 0;}
    // Painter fire: a fire bottle broke here - the renderer plays its baked burst and burning pool. False = not drawn.
    virtual bool PainterFireBottle(const Fvector& position, float seconds, u32 seed){return false;}
    virtual bool PainterFireBottleThrown(const Fvector& position, float seconds, u32 seed, const Fvector& flew){return false;}
    // Painter fire: burning fuel lands here; the fire spreads from it over what can burn. False = nothing started.
    virtual bool PainterFireIgnite(const Fvector& position, float radius, float seconds){return false;}
    // Painter fire: this body burns for at least `seconds` from now and carries the body fire. False = not drawn.
    virtual bool PainterFireBody(u16 id, float seconds){return false;}
    // Painter fire: how hot the spreading fire is at a place, 0 no fire .. 1 a big one.
    virtual float PainterFireHeat(const Fvector& position){return 0.f;}
    // firesoundspots: the fires being lit now (one per fire: place, size), at most `max`; their number
    virtual u32 PainterFireSpots(Fvector* positions, float* sizes, u32 max){return 0;}
    // Painter fire: a small flame is held to the ground here (a match, a lighter). False = fire is switched off.
    virtual bool PainterFireLight(const Fvector& position){return false;}
    // Painter fire: the nearest place where the spreading fire burns, within `radius`. False = none.
    virtual bool PainterFireNear(const Fvector& position, float radius, Fvector& nearest){return false;}
	virtual GenerationLevel get_generation() = 0;

	virtual bool is_sun_static() = 0;
	virtual DWORD get_dx_level() = 0;

	// Loading / Unloading
	virtual void create() = 0;
	virtual void destroy() = 0;
	virtual void reset_begin() = 0;
	virtual void reset_end() = 0;

	BENCH_SEC_SCRAMBLEVTBL1
	BENCH_SEC_SCRAMBLEVTBL3

	virtual void level_Load(IReader*) = 0;
	virtual void level_Unload() = 0;

	virtual size_t SectorsCount() { return size_t(0); }

	//virtual IDirect3DBaseTexture9* texture_load (LPCSTR fname, u32& msize) = 0;
	virtual HRESULT shader_compile(
		LPCSTR name,
		DWORD const* pSrcData,
		UINT SrcDataLen,
		LPCSTR pFunctionName,
		LPCSTR pTarget,
		DWORD Flags,
		int skinning, // the skinning mode the shader is compiled for (its SKIN defines)
		void*& result
	) = 0;

	// Information
	virtual void Statistics(CGameFont* F)
	{
	};

	virtual LPCSTR getShaderPath() = 0;
	// virtual ref_shader getShader (int id) = 0;
	virtual IRender_Sector* getSector(int id) = 0;
	virtual IRenderVisual* getVisual(int id) = 0;
	virtual IRender_Sector* detectSector(const Fvector& P) = 0;
	virtual IRender_Target* getTarget() = 0;

	// Main
	virtual IDSGraphManager* GetUI3DGraph() = 0;
	virtual void flush() = 0;
	virtual void add_Occluder(Fbox2& bb_screenspace) = 0; // mask screen region as oclluded (-1..1, -1..1)
	// virtual void add_StaticWallmark (ref_shader& S, const Fvector& P, float s, CDB::TRI* T, Fvector* V)=0;
	virtual void add_StaticWallmark(const wm_shader& S, const Fvector& P, float s, CDB::TRI* T, Fvector* V) = 0;
	// Prefer this function when possible
	virtual void add_StaticWallmark(IWallMarkArray* pArray, const Fvector& P, float s, CDB::TRI* T, Fvector* V, float ttl = 0.f, bool ignore_opt = false, bool random_rotation = true) = 0;

	// demonized: add user defined rotation to wallmark
	virtual void add_StaticWallmark(IWallMarkArray* pArray, const Fvector& P, float s, CDB::TRI* T, Fvector* V, float ttl, bool ignore_opt, float rotation) = 0;
    // Optional thermal value transport; legacy renderers preserve their normal draw.
    virtual void add_BloodWallmark(IWallMarkArray* array,const Fvector& P,float size,CDB::TRI* tri,Fvector* verts,
        float ttl,bool ignore_opt,float rotation,const BloodThermalStamp& stamp) {
        add_StaticWallmark(array,P,size,tri,verts,ttl,ignore_opt,rotation);
    }
	virtual void clear_static_wallmarks() = 0;
	//virtual void add_SkeletonWallmark (intrusive_ptr<CSkeletonWallmark> wm) = 0;
	//virtual void add_SkeletonWallmark (const Fmatrix* xf, CKinematics* obj, ref_shader& sh, const Fvector& start, const Fvector& dir, float size)=0;
	// Prefer this function when possible
	virtual void add_SkeletonWallmark(const Fmatrix* xf, IKinematics* obj, IWallMarkArray* pArray, const Fvector& start,
	                                  const Fvector& dir, float size, float ttl = 0.f, bool ignore_opt = false) = 0;

    virtual void add_BloodSkeletonWallmark(const Fmatrix* xf,IKinematics* obj,IWallMarkArray* array,const Fvector& start,
        const Fvector& dir,float size,float ttl,bool ignore_opt,const BloodThermalStamp& stamp){
        add_SkeletonWallmark(xf,obj,array,start,dir,size,ttl,ignore_opt);
    }
    virtual void remove_SkeletonWallmarksFromObject(IKinematics* obj) = 0;
    virtual void update_Wallmarks() = 0;

	//virtual IBlender* blender_create (CLASS_ID cls) = 0;
	//virtual void blender_destroy (IBlender* &) = 0;

	virtual IRender_ObjectSpecific* ros_create(IRenderable* parent) = 0;
	virtual void ros_destroy(IRender_ObjectSpecific*&) = 0;

	// Lighting/glowing
	virtual IRender_Light* light_create() = 0;

	virtual void light_destroy(IRender_Light* p_)
	{
	};
	virtual IRender_Glow* glow_create() = 0;

	virtual void glow_destroy(IRender_Glow* p_)
	{
	};

	// Models
	virtual IRenderVisual* model_CreateParticles(LPCSTR name) = 0;
	// virtual IRender_DetailModel* model_CreateDM (IReader* F) = 0;
	//virtual IRenderDetailModel* model_CreateDM (IReader* F) = 0;
	//virtual IRenderVisual* model_Create (LPCSTR name, IReader* data=0) = 0;
	virtual IRenderVisual* model_Create(LPCSTR name, IReader* data = 0) = 0;
	virtual IRenderVisual* model_CreateChild(LPCSTR name, IReader* data) = 0;
	virtual IRenderVisual* model_Duplicate(IRenderVisual* V) = 0;
	//virtual void model_Delete (IRenderVisual* & V, BOOL bDiscard=FALSE) = 0;
	virtual void model_Delete(IRenderVisual*& V, BOOL bDiscard = FALSE) = 0;
	virtual void model_Delete_Deffered(IRenderVisual*& V) = 0;
	// virtual void model_Delete (IRender_DetailModel* & F) = 0;
	virtual void model_Logging(BOOL bEnable) = 0;
	virtual void models_Prefetch() = 0;
	virtual void models_PrefetchOne(LPCSTR name, bool assert = true) = 0;
	virtual void models_PrepareHud(LPCSTR name, bool imminent = false) {}
	virtual void models_Clear(BOOL b_complete) = 0; 
	virtual bool models_Exists(LPCSTR name, bool no_prefetch = false) = 0;
	
	//  antglobes: Sun Values
	virtual Fvector GetSunPosition() { static Fvector default_pos; return default_pos; };
	virtual Fcolor GetSunColor() { static Fcolor default_color; return default_color; };
	virtual float GetSunIntensity() { static float default_intensity; return default_intensity; };
	virtual bool IsSun() { static bool is_sun_visible; return is_sun_visible; }

	//antglobes: Selective DDS Screenshot
	virtual void TakeScreenshot(LPCSTR path, Fvector2 dimensions, DxEncoding encoding = eDXE_A8R8G8B8) = 0;

	// Occlusion culling
	virtual BOOL occ_visible(vis_data& V) = 0;
	virtual BOOL occ_visible(Fbox& B) = 0;
	virtual BOOL occ_visible(sPoly& P) = 0;

	// Main
	virtual void Calculate() = 0;
	virtual void Render() = 0;
	virtual void RenderUI3DDirect() = 0;
	// Renderers without an atlas use RenderUI3DDirect for each icon.
	// Return allocated dimensions, not pending console settings; resolution is the live icon scale.
	virtual bool GetUI3DIconAtlasInfo(u32& width, u32& height, float& resolution) { return false; }
	virtual bool BeginUI3DIconAtlas() { return false; }
	virtual void BeginUI3DIconAtlasItem() {}
	virtual void EndUI3DIconAtlas() {}

	virtual void Screenshot(ScreenshotMode mode = SM_NORMAL, LPCSTR name = 0) = 0;
	virtual void Screenshot(ScreenshotMode mode, CMemoryWriter& memory_writer) = 0;
	virtual void ScreenshotAsyncBegin() = 0;
	virtual void ScreenshotAsyncEnd(CMemoryWriter& memory_writer) = 0;

	// Particles
	virtual void ExportParticles()
	{
	}

	virtual void ImportParticles()
	{
	}

	// Render mode
	virtual void rmNear() = 0;
	virtual void rmFar() = 0;
	virtual void rmNormal() = 0;
	virtual u32 memory_usage() { return 0; }
	virtual u32 active_phase() = 0; //Swartz: actor shadow
	virtual void RenderToTarget(RRT target) = 0;

	// GPU timeline scope around a pass drawn from outside the renderer
	virtual u32 ScopeBegin(LPCWSTR name) { return u32(-1); }
	virtual void ScopeEnd(u32 scope) {}

	// Constructor/destructor
	virtual ~IRender_interface();
protected:
	virtual void ScreenshotImpl(ScreenshotMode mode, LPCSTR name, CMemoryWriter* memory_writer) = 0;
public:
	// Texture reuse across a level change (r4_level_transition.cpp); appended to keep the existing slots.
	virtual void PrepareLevelTransition(LPCSTR) {}
	virtual void FinishLevelTransition() {}
	// The instance is a weapon with its magnifier flipped aside, up_visual its model with the magnifier up
	// (V0.4 scope glass by geometry, scope_glass_eyepiece.cpp); appended to keep the existing slots.
	virtual void scope_glass_flipped(IRenderVisual* instance, LPCSTR up_visual) {}
    virtual bool PainterFireBottleContact(const Fvector& position,float seconds,u32 seed,const Fvector& flew,const Fvector& hit){return PainterFireBottleThrown(position,seconds,seed,flew);}
    virtual void OnPlayableLevel() {}
};

//extern ENGINE_API IRender_interface* Render;

// Times a pass drawn from xrGame or xrEngine on the GPU timeline, with a profiler zone of the same name
struct render_scope
{
	u32 scope;
	render_scope(LPCWSTR name) : scope(::Render->ScopeBegin(name)) {}
	~render_scope() { ::Render->ScopeEnd(scope); }
};

#define RENDER_SCOPE(Name) PROF_EVENT(#Name, PROF_CAT(Rendering)); render_scope renderScope##Name(L#Name)

#endif
