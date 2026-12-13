#include "stdafx.h"

#include "NGXWrapper.h"
#include "NgxSuperResolution.h"
#include "../xrRenderDX10/dx12PresentationBridge.h"

SLWrapper g_SLWrapper;

extern u32 ps_r_dlsspreset_token;
extern u32 ps_r_upscaler_qual_token;

namespace
{
void LogNgx(const char* message) { Msg("%s", message); }

ngx_sr::Mode ModeFromToken(u32 token)
{
    switch (token)
    {
    case 2: return ngx_sr::Mode::Quality;
    case 3: return ngx_sr::Mode::Balanced;
    case 4: return ngx_sr::Mode::Performance;
    case 5: return ngx_sr::Mode::UltraPerformance;
    default: return ngx_sr::Mode::DLAA;
    }
}
}

void SLWrapper::SL_Init()
{
    // NGX itself is initialized in SL_DLSS_Init (it needs the device only).
    m_SLInit = HW.pDevice != nullptr;
}

void SLWrapper::SL_DLSS_Init()
{
    if (m_bDlssInit)
        return;

    string_path cache;
    FS.update_path(cache, "$app_data_root$", "");
    wchar_t wideCache[MAX_PATH] = {};
    if (!MultiByteToWideChar(CP_ACP, 0, cache, -1, wideCache, MAX_PATH))
    {
        Msg("! [DLSS SR] Cannot convert the application-data path for NGX");
        return;
    }

    if (!ngx_sr::Initialize(HW.pDevice, wideCache, LogNgx))
    {
        Msg("! [DLSS SR] NVIDIA DLSS is not available (needs an RTX GPU, a recent driver and nvngx_dlss.dll beside the exe).");
        return;
    }

    Msg("- [DLSS SR] NVIDIA DLSS is available (native NGX).");
    m_bDlssInit = true;
}

int SLWrapper::Update_DLSSOptions()
{
    // Settings are compared every evaluation; dropping the feature also resets history.
    ngx_sr::ReleaseFeature();
    return 0;
}

bool SLWrapper::SL_Reflex_Available()
{
    return HW.presentationBridge && HW.presentationBridge->ReflexReady();
}

void SLWrapper::SL_DLSS_Evaluate()
{
    if (!m_bDlssInit)
    {
        Msg("! [DLSS SR] SL_DLSS_Evaluate() called without a working DLSS initialization.");
        return;
    }

    CRenderTarget* pTarget = RImplementation.Target;

    ngx_sr::Settings settings;
    settings.renderWidth = Device.Real_Width;
    settings.renderHeight = Device.Real_Height;
    settings.displayWidth = Device.Target_Width;
    settings.displayHeight = Device.Target_Height;
    settings.mode = ModeFromToken(ps_r_upscaler_qual_token);
    settings.preset = ps_r_dlsspreset_token;
    settings.hdr = RImplementation.o.dx11_hdr10 != 0;

    ngx_sr::Inputs inputs;
    inputs.color = pTarget->rt_Generic_0->pSurface;
    inputs.output = pTarget->rt_sceneAA->pSurface;
    inputs.depth = pTarget->rt_tempzb->pSurface; // display-sized copy of the base depth; render rect at the origin
    inputs.motion = pTarget->rt_ssfx_motion_vectors->pSurface;
    // Same sample as the projection jitter (Blender_Recorder_StandartBinding), in pixels, +Y down.
    const Fvector2& halton = Device.HaltonJittering[Device.dwFrame % 72];
    inputs.jitterX = halton.x;
    inputs.jitterY = -halton.y;
    // SSS motion vectors are UV displacements (current - previous): negate and scale to pixels.
    inputs.motionScaleX = -float(Device.Real_Width);
    inputs.motionScaleY = -float(Device.Real_Height);
    inputs.deltaMilliseconds = Device.fTimeDelta * 1000.f;

    ngx_sr::Evaluate(settings, inputs);
}

void SLWrapper::SL_Shutdown()
{
    ngx_sr::Shutdown();
    m_bDlssInit = false;
    m_SLInit = false;
}

SLWrapper::~SLWrapper()
{
    // The device is gone at static destruction; NGX was shut down in CRenderDevice::Destroy.
}
