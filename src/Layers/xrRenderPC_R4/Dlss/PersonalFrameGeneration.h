#pragma once
struct ID3D11Texture2D;
// DLSS frame generation glue for the SSS 24 renderer. Ported from the Squared Away
// DLSS-FG build (Brodrigz/OGSR/xrSimpAI lineage); the PiP/bodycam scope paths are dropped.
namespace personal_fg
{
void BeginSimulation();
void BeginRender();
void EndPresent();
// Call right after DLSS/FSR upscaling: render-size motion vectors plus the jittered
// hardware depth (may be display-sized with the render rect at the origin).
void CaptureScene(ID3D11Texture2D* depth, ID3D11Texture2D* motion);
// Call once the final post-processed scene is in the back buffer, before 2D UI.
void CaptureHudless();
void Reset();
bool ReflexLimitsFrames();
bool NeedsHudless();
}
