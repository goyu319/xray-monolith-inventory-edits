// Compiled without the engine precompiled header (see xrRender_R4.vcxproj): the NGX
// helpers need the plain Windows/C++ headers and NOMINMAX.
#include "NgxSuperResolution.h"
#include <wrl/client.h>
#include <cstdio>
#include <cmath>
#include "../../../sdk/DLSS/include/nvsdk_ngx.h"
#include "../../../sdk/DLSS/include/nvsdk_ngx_helpers.h"

namespace ngx_sr
{
namespace
{
using Microsoft::WRL::ComPtr;

ComPtr<ID3D11Device> g_device;
ComPtr<ID3D11DeviceContext1> g_context;
ComPtr<ID3DDeviceContextState> g_state;
ComPtr<ID3D11Texture2D> g_exposure;
NVSDK_NGX_Parameter* g_parameters = nullptr;
NVSDK_NGX_Handle* g_feature = nullptr;
Settings g_settings;
Log g_log = nullptr;
bool g_initialized = false, g_failed = false, g_resetNext = true;

void Report(const char* stage, NVSDK_NGX_Result result)
{
    if (!g_log) return;
    char message[512];
    const wchar_t* text = GetNGXResultAsString(result);
    std::snprintf(message, sizeof(message), "! [DLSS SR] %s failed: %ls (0x%08X)", stage, text ? text : L"unknown", unsigned(result));
    g_log(message);
}

bool Check(NVSDK_NGX_Result result, const char* stage)
{
    if (NVSDK_NGX_SUCCEED(result)) return true;
    Report(stage, result);
    return false;
}

NVSDK_NGX_PerfQuality_Value Quality(Mode mode)
{
    switch (mode)
    {
    case Mode::Quality: return NVSDK_NGX_PerfQuality_Value_MaxQuality;
    case Mode::Balanced: return NVSDK_NGX_PerfQuality_Value_Balanced;
    case Mode::Performance: return NVSDK_NGX_PerfQuality_Value_MaxPerf;
    case Mode::UltraPerformance: return NVSDK_NGX_PerfQuality_Value_UltraPerformance;
    default: return NVSDK_NGX_PerfQuality_Value_DLAA;
    }
}

// NGX may change pipeline bindings: run it inside a private context state so the
// engine's cached D3D11 state (including UAVs) stays accurate.
struct PrivateState
{
    ComPtr<ID3DDeviceContextState> previous;
    PrivateState() { g_context->SwapDeviceContextState(g_state.Get(), &previous); }
    ~PrivateState()
    {
        g_context->ClearState(); // never keep references to engine resources in our state
        g_context->SwapDeviceContextState(previous.Get(), nullptr);
    }
};

bool Create(const Settings& s)
{
    ReleaseFeature();
    if (!g_parameters || !s.renderWidth || !s.renderHeight || s.renderWidth > s.displayWidth || s.renderHeight > s.displayHeight)
    {
        if (g_log) g_log("! [DLSS SR] invalid render/display size for feature creation");
        return false;
    }

    // SDR is already exposed by the engine: supply explicit unity exposure. (OptiScaler's
    // D3D11 path otherwise recreates its backend to enable auto exposure.)
    if (!s.hdr)
    {
        D3D11_TEXTURE2D_DESC desc = {};
        desc.Width = desc.Height = desc.MipLevels = desc.ArraySize = 1;
        desc.SampleDesc.Count = 1;
        desc.Format = DXGI_FORMAT_R32_FLOAT;
        desc.BindFlags = D3D11_BIND_SHADER_RESOURCE;
        const float unity = 1.f;
        D3D11_SUBRESOURCE_DATA initial = {};
        initial.pSysMem = &unity;
        initial.SysMemPitch = sizeof(unity);
        if (FAILED(g_device->CreateTexture2D(&desc, &initial, g_exposure.ReleaseAndGetAddressOf())))
        {
            if (g_log) g_log("! [DLSS SR] exposure texture allocation failed");
            return false;
        }
    }

    // Parameters survive feature re-creation: overwrite every mode's preset hint.
    const char* const hints[] = {NVSDK_NGX_Parameter_DLSS_Hint_Render_Preset_DLAA,
        NVSDK_NGX_Parameter_DLSS_Hint_Render_Preset_Quality,
        NVSDK_NGX_Parameter_DLSS_Hint_Render_Preset_Balanced,
        NVSDK_NGX_Parameter_DLSS_Hint_Render_Preset_Performance,
        NVSDK_NGX_Parameter_DLSS_Hint_Render_Preset_UltraPerformance,
        NVSDK_NGX_Parameter_DLSS_Hint_Render_Preset_UltraQuality};
    for (const char* hint : hints)
        g_parameters->Set(hint, s.preset);

    NVSDK_NGX_DLSS_Create_Params create = {};
    create.Feature.InWidth = s.renderWidth;
    create.Feature.InHeight = s.renderHeight;
    create.Feature.InTargetWidth = s.displayWidth;
    create.Feature.InTargetHeight = s.displayHeight;
    create.Feature.InPerfQualityValue = Quality(s.mode);
    create.InFeatureCreateFlags = NVSDK_NGX_DLSS_Feature_Flags_MVLowRes;
    if (s.hdr) create.InFeatureCreateFlags |= NVSDK_NGX_DLSS_Feature_Flags_IsHDR | NVSDK_NGX_DLSS_Feature_Flags_AutoExposure;

    NVSDK_NGX_Result result;
    {
        PrivateState state;
        result = NGX_D3D11_CREATE_DLSS_EXT(g_context.Get(), &g_feature, g_parameters, &create);
    }
    if (!Check(result, "DLSS feature creation"))
    {
        ReleaseFeature();
        return false;
    }
    g_settings = s;
    g_resetNext = true;
    if (g_log)
    {
        char message[256];
        std::snprintf(message, sizeof(message), "- [DLSS SR] Native NGX feature ready: %ux%u -> %ux%u, mode=%u, preset=%u, hdr=%u",
            s.renderWidth, s.renderHeight, s.displayWidth, s.displayHeight, unsigned(s.mode), s.preset, unsigned(s.hdr));
        g_log(message);
    }
    return true;
}
}

bool Initialize(ID3D11Device* device, const wchar_t* cachePath, Log log)
{
    if (g_initialized && g_device.Get() == device) return g_parameters != nullptr;
    Shutdown();
    g_log = log;
    if (!device || !cachePath || !*cachePath) return false;

    ComPtr<ID3D11Device1> device1;
    ComPtr<ID3D11DeviceContext> immediate;
    device->GetImmediateContext(&immediate);
    if (FAILED(device->QueryInterface(IID_PPV_ARGS(&device1))) || FAILED(immediate.As(&g_context)))
    {
        if (g_log) g_log("! [DLSS SR] D3D11.1 context-state support is required");
        Shutdown();
        return false;
    }
    const D3D_FEATURE_LEVEL level = device->GetFeatureLevel();
    D3D_FEATURE_LEVEL selected;
    if (FAILED(device1->CreateDeviceContextState(0, &level, 1, D3D11_SDK_VERSION, __uuidof(ID3D11Device), &selected, &g_state)))
    {
        if (g_log) g_log("! [DLSS SR] CreateDeviceContextState failed");
        Shutdown();
        return false;
    }
    g_device = device;
    // Stable project identifier for this integration (not a borrowed NVIDIA application ID).
    if (!Check(NVSDK_NGX_D3D11_Init_with_ProjectID("6f27fb13-3c63-4b18-8f66-503897a6aabe", NVSDK_NGX_ENGINE_TYPE_CUSTOM,
        "xray-monolith-sss24", cachePath, device), "NGX D3D11 initialization"))
    {
        Shutdown();
        return false;
    }
    g_initialized = true;
    if (!Check(NVSDK_NGX_D3D11_GetCapabilityParameters(&g_parameters), "NGX capabilities"))
    {
        Shutdown();
        return false;
    }
    int available = 0;
    if (!Check(g_parameters->Get(NVSDK_NGX_Parameter_SuperSampling_Available, &available), "DLSS availability") || !available)
    {
        if (g_log) g_log("! [DLSS SR] DLSS is unavailable on this GPU/driver/runtime (nvngx_dlss.dll beside the exe?)");
        Shutdown();
        return false;
    }
    return true;
}

bool Available() { return g_parameters != nullptr; }

bool Evaluate(const Settings& settings, const Inputs& in)
{
    if (!g_parameters) return false;
    if (!in.color || !in.depth || !in.motion || !in.output || in.color == in.output) return false;
    if (!g_feature || settings != g_settings)
    {
        g_failed = false;
        if (!Create(settings)) { g_failed = true; return false; }
    }
    if (g_failed) return false;

    NVSDK_NGX_D3D11_DLSS_Eval_Params eval = {};
    eval.Feature.pInColor = in.color;
    eval.Feature.pInOutput = in.output;
    eval.pInDepth = in.depth;
    eval.pInMotionVectors = in.motion;
    eval.InJitterOffsetX = in.jitterX;
    eval.InJitterOffsetY = in.jitterY;
    eval.InMVScaleX = in.motionScaleX;
    eval.InMVScaleY = in.motionScaleY;
    eval.InRenderSubrectDimensions = {g_settings.renderWidth, g_settings.renderHeight};
    eval.InReset = (in.reset || g_resetNext) ? 1 : 0;
    eval.InFrameTimeDeltaInMsec = std::isfinite(in.deltaMilliseconds) && in.deltaMilliseconds > 0 ? in.deltaMilliseconds : 16.6f;
    eval.InPreExposure = eval.InExposureScale = 1.0f;
    eval.pInExposureTexture = g_exposure.Get();

    NVSDK_NGX_Result result;
    {
        PrivateState state;
        result = NGX_D3D11_EVALUATE_DLSS_EXT(g_context.Get(), g_feature, g_parameters, &eval);
    }
    if (!Check(result, "DLSS evaluation (disabled until settings change or vid_restart)"))
    {
        g_failed = true;
        return false;
    }
    g_resetNext = false;
    return true;
}

void ReleaseFeature()
{
    if (g_feature) Check(NVSDK_NGX_D3D11_ReleaseFeature(g_feature), "DLSS feature release");
    g_feature = nullptr;
    g_exposure.Reset();
    g_settings = {};
    g_resetNext = true;
}

void Shutdown()
{
    ReleaseFeature();
    if (g_parameters) Check(NVSDK_NGX_D3D11_DestroyParameters(g_parameters), "NGX parameter release");
    g_parameters = nullptr;
    if (g_initialized) Check(NVSDK_NGX_D3D11_Shutdown1(g_device.Get()), "NGX shutdown");
    g_initialized = false;
    g_failed = false;
    g_state.Reset();
    g_context.Reset();
    g_device.Reset();
}
}
