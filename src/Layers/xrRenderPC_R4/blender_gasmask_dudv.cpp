#include "stdafx.h"

#include "blender_gasmask_dudv.h"

CBlender_gasmask_dudv::CBlender_gasmask_dudv() { description.CLS = 0; }

CBlender_gasmask_dudv::~CBlender_gasmask_dudv()
{
}

void CBlender_gasmask_dudv::Compile(CBlender_Compile& C)
{
	IBlender::Compile(C);

	C.r_Pass("stub_screen_space", "gasmask_dudv", FALSE, FALSE, FALSE);
	C.r_dx10Texture("s_image", dlss::Configured() ? "$user$dlss_post_source" : r2_RT_generic0);
	C.r_dx10Texture("s_mask_droplets", "shaders\\gasmasks\\mask_droplets");

	C.r_dx10Texture("s_mask_nm_1", "shaders\\gasmasks\\mask_nm_1");
	C.r_dx10Texture("s_mask_nm_2", "shaders\\gasmasks\\mask_nm_2");
	C.r_dx10Texture("s_mask_nm_3", "shaders\\gasmasks\\mask_nm_3");
	C.r_dx10Texture("s_mask_nm_4", "shaders\\gasmasks\\mask_nm_4");
	C.r_dx10Texture("s_mask_nm_5", "shaders\\gasmasks\\mask_nm_5");
	C.r_dx10Texture("s_mask_nm_6", "shaders\\gasmasks\\mask_nm_6");
	C.r_dx10Texture("s_mask_nm_7", "shaders\\gasmasks\\mask_nm_7");
	C.r_dx10Texture("s_mask_nm_8", "shaders\\gasmasks\\mask_nm_8");
	C.r_dx10Texture("s_mask_nm_9", "shaders\\gasmasks\\mask_nm_9");
	C.r_dx10Texture("s_mask_nm_10", "shaders\\gasmasks\\mask_nm_10");
	// GOYU (2026-12-04): GlassFX layer (scratches/grime, glass normal, edge refraction, vignette) for the
	// GOYU All-in-One gas mask shader. The shader checks the refraction map is bound before using any of it,
	// so a missing texture file only shows up as the usual missing-texture log line.
	C.r_dx10Texture("s_goyu_gfx_glass", "shaders\\gasmasks\\goyu_glassfx");
	C.r_dx10Texture("s_goyu_gfx_n", "shaders\\gasmasks\\goyu_glassfx_n");
	C.r_dx10Texture("s_goyu_gfx_refr", "shaders\\gasmasks\\goyu_glassfx_refr");
	C.r_dx10Texture("s_goyu_gfx_vig", "shaders\\gasmasks\\goyu_glassfx_vig");
	
	C.r_dx10Sampler("smp_base");
	C.r_dx10Sampler("smp_nofilter");
	C.r_dx10Sampler("smp_rtlinear");
	C.r_End();
}
