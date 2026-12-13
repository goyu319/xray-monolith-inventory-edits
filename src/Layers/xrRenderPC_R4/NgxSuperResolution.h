#pragma once

// Native NGX (no Streamline) DLSS Super Resolution for the SSS 24 upscaling path.
// Streamline is reserved for the DLSS frame generation presentation bridge: only one
// Streamline runtime may exist in the process, and it runs on the D3D12 bridge device.
#include <d3d11_1.h>

namespace ngx_sr
{
using Log = void (*)(const char* message);

// NGX performance/quality value per SSS 24 "ssfx_upscaler_resolution" token.
enum class Mode : unsigned { DLAA, Quality, Balanced, Performance, UltraPerformance };

struct Settings
{
    unsigned renderWidth = 0, renderHeight = 0;
    unsigned displayWidth = 0, displayHeight = 0;
    Mode mode = Mode::DLAA;
    unsigned preset = 0; // NVSDK_NGX_DLSS_Hint_Render_Preset value (0 = default, 12 = L, 13 = M)
    bool hdr = false;
    bool operator==(const Settings& o) const
    {
        return renderWidth == o.renderWidth && renderHeight == o.renderHeight && displayWidth == o.displayWidth &&
            displayHeight == o.displayHeight && mode == o.mode && preset == o.preset && hdr == o.hdr;
    }
    bool operator!=(const Settings& o) const { return !(*this == o); }
};

struct Inputs
{
    ID3D11Texture2D* color = nullptr; // render-size scene color
    ID3D11Texture2D* depth = nullptr; // hardware depth; may be display-sized with the render rect at the origin
    ID3D11Texture2D* motion = nullptr; // render-size motion vectors
    ID3D11Texture2D* output = nullptr; // display-size UAV target
    float jitterX = 0, jitterY = 0; // pixels
    float motionScaleX = 0, motionScaleY = 0;
    float deltaMilliseconds = 0;
    bool reset = false;
};

bool Initialize(ID3D11Device* device, const wchar_t* cachePath, Log log);
bool Available();
// Creates or recreates the DLSS feature whenever the settings change.
bool Evaluate(const Settings& settings, const Inputs& inputs);
void ReleaseFeature();
void Shutdown();
}
