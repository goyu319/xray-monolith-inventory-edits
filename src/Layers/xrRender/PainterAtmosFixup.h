#pragma once
// Painter V13 for Atmospherics 2.69 RC8 and later: blood decals without RC8's checker pattern.
// RC8 keeps a material code in the lowest two bits of the albedo colour (atmos_hud_mtl.h) and draws its blood decals opaque
// behind a per-pixel threshold so those bits stay whole: a checker pattern wherever a decal is see-through. When the installed
// blood decal program carries painter_atmos_fixup (RC8 with Painter V13 2026120102 or later), the wallmark pass of each view
// (main view and scope view, with or without DLSS / FSR):
//   1 copies the albedo target (before),
//   2 draws the blood decal slots first with a blend override (colour SRC_ALPHA / INV_SRC_ALPHA, the albedo's gloss channel
//     ONE / INV_SRC_ALPHA so it keeps the cover, heat SRC_ALPHA / INV_SRC_ALPHA) while the programs return their plain colour
//     and coverage (PainterAtmosState.h),
//   3 copies the albedo again (after) and draws one full-screen pass (painter_atmos_fixup.vs / .ps) that writes the colour
//     with RC8's material code put back, and the gloss,
//   4 draws the other wallmark slots as before.
// Anything else (other shader sets, MSAA, the pass programs missing, a texture failing): nothing here runs and the wallmark
// pass is the old one, slot for slot.
#include "PainterAtmosState.h"

#ifdef USE_DX11
#include "PainterSoftShader.h"
#include "BloodThermalWallmark.h"

namespace painter_atmos_fixup
{
// every pass of this shader reads painter_atmos_fixup (Painter's RC8 blood decal program)
inline bool carries(const ref_shader& shader)
{
    if (!shader || !shader->E[0] || shader->E[0]->passes.empty())
        return false;
    static shared_str name("painter_atmos_fixup");
    for (const auto& pass : shader->E[0]->passes)
    {
        if (!pass || !pass->constants)
            return false;
        const R_constant* c = pass->constants->get(name);
        if (!c || c->type != RC_float || c->unusedInAllStages)
            return false;
    }
    return true;
}
// a blood decal slot drawn through the pass
inline bool armed(const ref_shader& shader)
{
    return carries(shader) && BloodThermalWallmark::Compatible(shader);
}

class Blender final : public IBlender
{
public:
    Blender() { description.CLS = 0; }
    LPCSTR getComment() override { return "Painter V13 Atmospherics RC8 decal pass"; }
    BOOL canBeDetailed() override { return FALSE; }
    BOOL canBeLMAPped() override { return FALSE; }
    void Compile(CBlender_Compile& C) override
    {
        IBlender::Compile(C);
        if (C.iElement != 0)
            return;
        C.r_Pass("painter_atmos_fixup", "painter_atmos_fixup", FALSE, FALSE, FALSE);
        C.r_End();
    }
};

struct Copies
{
    ID3D11Texture2D* source = nullptr; // the albedo these copies belong to (compared, never used)
    D3D11_TEXTURE2D_DESC desc{};
    ID3D11Texture2D* texture[2] = {};
    ID3D11ShaderResourceView* view[2] = {};
    u32 frame = 0;
    void release()
    {
        for (int k = 0; k < 2; ++k)
        {
            if (view[k])
                view[k]->Release();
            if (texture[k])
                texture[k]->Release();
            view[k] = nullptr;
            texture[k] = nullptr;
        }
        source = nullptr;
    }
};

struct State
{
    ID3D11Device* device = nullptr;
    ID3D11BlendState* blend = nullptr;
    bool program_tried = false;
    ref_shader program;
    ref_geom quad;
    ID3DVertexBuffer* quad_vb = nullptr;
    Copies copies[4]; // main view, scope view (and a spare while one is resized)
    void release()
    {
        painter_atmos_fixup_blend() = nullptr;
        painter_atmos_fixup_live() = false;
        for (auto& c : copies)
            c.release();
        if (blend)
            blend->Release();
        blend = nullptr;
        program.destroy();
        program_tried = false;
        quad.destroy();
        quad_vb = nullptr;
        device = nullptr;
    }
};
// never destroyed at exit: the renderer releases it (CWallmarksEngine) while its resource manager still exists
inline State& state()
{
    static State* s = new State;
    return *s;
}
inline void release() { state().release(); }

inline bool ensure_device(State& s)
{
    if (s.device != HW.pDevice)
    {
        s.release();
        s.device = HW.pDevice;
    }
    if (!s.device)
        return false;
    if (!s.blend)
    {
        D3D11_BLEND_DESC b{};
        b.AlphaToCoverageEnable = FALSE;
        b.IndependentBlendEnable = TRUE;
        for (int k = 0; k < 8; ++k)
        {
            D3D11_RENDER_TARGET_BLEND_DESC& r = b.RenderTarget[k];
            r.BlendEnable = TRUE;
            r.SrcBlend = D3D11_BLEND_SRC_ALPHA;
            r.DestBlend = D3D11_BLEND_INV_SRC_ALPHA;
            r.BlendOp = D3D11_BLEND_OP_ADD;
            r.SrcBlendAlpha = k == 0 ? D3D11_BLEND_ONE : D3D11_BLEND_SRC_ALPHA;
            r.DestBlendAlpha = D3D11_BLEND_INV_SRC_ALPHA;
            r.BlendOpAlpha = D3D11_BLEND_OP_ADD;
            r.RenderTargetWriteMask = D3D11_COLOR_WRITE_ENABLE_ALL;
        }
        if (FAILED(s.device->CreateBlendState(&b, &s.blend)))
            s.blend = nullptr;
    }
    return s.blend != nullptr;
}

inline bool ensure_program(State& s)
{
    if (!s.program_tried)
    {
        s.program_tried = true;
        string_path vs_file, ps_file;
        strconcat(sizeof(vs_file), vs_file, ::Render->getShaderPath(), "painter_atmos_fixup.vs");
        strconcat(sizeof(ps_file), ps_file, ::Render->getShaderPath(), "painter_atmos_fixup.ps");
        if (FS.exist("$game_shaders$", vs_file) && FS.exist("$game_shaders$", ps_file))
        {
            const int skinning = Engine.External.GetSkinningMode();
            const s32 sample = ::Render->m_MSAASample;
            Engine.External.SetSkinningMode(-1);
            ::Render->m_MSAASample = -1;
            {
                // a program that fails to compile comes back null here (nothing is drawn, the old pass stays)
                PainterSoftShaderGuard soft;
                ref_vs vs;
                ref_ps ps;
                vs = DEV->_CreateVS("painter_atmos_fixup");
                ps = DEV->_CreatePS("painter_atmos_fixup");
                if (vs && vs->vs && ps && ps->ps)
                {
                    Blender blender;
                    s.program.create(&blender, "painter_atmos_fixup");
                }
            }
            Engine.External.SetSkinningMode(skinning);
            ::Render->m_MSAASample = sample;
        }
    }
    return s.program && s.program->E[0] && !s.program->E[0]->passes.empty() && s.program->E[0]->passes[0] &&
        s.program->E[0]->passes[0]->ps && s.program->E[0]->passes[0]->ps->ps && s.program->E[0]->passes[0]->vs &&
        s.program->E[0]->passes[0]->vs->vs;
}

inline bool ensure_quad(State& s)
{
    ID3DVertexBuffer* vb = RCache.Vertex.Buffer();
    if (!vb || !RCache.QuadIB)
        return false;
    if (!s.quad || s.quad_vb != vb)
    {
        s.quad.create(FVF::F_TL, vb, RCache.QuadIB);
        s.quad_vb = vb;
    }
    return !!s.quad;
}

inline DXGI_FORMAT view_format(DXGI_FORMAT f)
{
    switch (f)
    {
    case DXGI_FORMAT_R8G8B8A8_TYPELESS:
    case DXGI_FORMAT_R8G8B8A8_UNORM: return DXGI_FORMAT_R8G8B8A8_UNORM;
    case DXGI_FORMAT_B8G8R8A8_TYPELESS:
    case DXGI_FORMAT_B8G8R8A8_UNORM: return DXGI_FORMAT_B8G8R8A8_UNORM;
    case DXGI_FORMAT_R16G16B16A16_TYPELESS:
    case DXGI_FORMAT_R16G16B16A16_FLOAT: return DXGI_FORMAT_R16G16B16A16_FLOAT;
    case DXGI_FORMAT_R16G16B16A16_UNORM: return DXGI_FORMAT_R16G16B16A16_UNORM;
    default: return DXGI_FORMAT_UNKNOWN;
    }
}

// the two copies of this albedo target (made at its size and format on first use)
inline Copies* copies_for(State& s, ID3D11Texture2D* albedo)
{
    D3D11_TEXTURE2D_DESC d{};
    albedo->GetDesc(&d);
    if (d.SampleDesc.Count != 1 || d.ArraySize != 1 || d.MipLevels != 1)
        return nullptr;
    const DXGI_FORMAT format = view_format(d.Format);
    if (format == DXGI_FORMAT_UNKNOWN)
        return nullptr;
    for (auto& c : s.copies)
        if (c.source == albedo && c.desc.Width == d.Width && c.desc.Height == d.Height && c.desc.Format == d.Format)
        {
            c.frame = Device.dwFrame;
            return &c;
        }
    Copies* pick = nullptr;
    for (auto& c : s.copies)
        if (!c.source)
        {
            pick = &c;
            break;
        }
    if (!pick)
    {
        pick = &s.copies[0];
        for (auto& c : s.copies)
            if (c.frame < pick->frame)
                pick = &c;
    }
    pick->release();
    D3D11_TEXTURE2D_DESC n = d;
    n.BindFlags = D3D11_BIND_SHADER_RESOURCE;
    n.CPUAccessFlags = 0;
    n.MiscFlags = 0;
    n.Usage = D3D11_USAGE_DEFAULT;
    D3D11_SHADER_RESOURCE_VIEW_DESC v{};
    v.Format = format;
    v.ViewDimension = D3D11_SRV_DIMENSION_TEXTURE2D;
    v.Texture2D.MostDetailedMip = 0;
    v.Texture2D.MipLevels = 1;
    for (int k = 0; k < 2; ++k)
        if (FAILED(s.device->CreateTexture2D(&n, nullptr, &pick->texture[k])) || !pick->texture[k] ||
            FAILED(s.device->CreateShaderResourceView(pick->texture[k], &v, &pick->view[k])) || !pick->view[k])
        {
            pick->release();
            return nullptr;
        }
    pick->source = albedo;
    pick->desc = d;
    pick->frame = Device.dwFrame;
    return pick;
}

// One view's wallmark pass. begin() before the slots (false: the old pass), resolve() between the blood decal slots and
// the others. The switches are off again on every way out.
class View
{
public:
    View() = default;
    View(const View&) = delete;
    View& operator=(const View&) = delete;
    ~View()
    {
        off();
        if (albedo)
            albedo->Release();
    }
    bool split() const { return split_; }

    bool begin()
    {
        if (RImplementation.o.dx10_msaa)
            return false;
        State& s = state();
        if (!ensure_device(s) || !ensure_program(s) || !ensure_quad(s))
            return false;
        ID3DRenderTargetView* rtv = RCache.get_RT(0); // the albedo target phase_wallmarks set
        if (!rtv)
            return false;
        ID3D11Resource* resource = nullptr;
        rtv->GetResource(&resource);
        if (!resource)
            return false;
        resource->QueryInterface(__uuidof(ID3D11Texture2D), reinterpret_cast<void**>(&albedo));
        resource->Release();
        if (!albedo)
            return false;
        copies = copies_for(s, albedo);
        if (!copies)
            return false;
        HW.pContext->CopyResource(copies->texture[0], albedo);
        painter_atmos_fixup_blend() = s.blend;
        painter_atmos_fixup_live() = true;
        RCache.set_Constants((R_constant_table*)nullptr); // the next decal program reads its switch again
        switched = true;
        split_ = true;
        return true;
    }

    void resolve()
    {
        if (!switched)
            return;
        off();
        State& s = state();
        HW.pContext->CopyResource(copies->texture[1], albedo);
        RCache.set_RT(nullptr, 1);
        u32 offset = 0;
        FVF::TL* v = static_cast<FVF::TL*>(RCache.Vertex.Lock(4, s.quad->vb_stride, offset));
        v[0].set(-1.f, -1.f, 0.f, 1.f, 0xffffffff, 0.f, 1.f);
        v[1].set(-1.f, 1.f, 0.f, 1.f, 0xffffffff, 0.f, 0.f);
        v[2].set(1.f, -1.f, 0.f, 1.f, 0xffffffff, 1.f, 1.f);
        v[3].set(1.f, 1.f, 0.f, 1.f, 0xffffffff, 1.f, 0.f);
        RCache.Vertex.Unlock(4, s.quad->vb_stride);
        RCache.set_Element(s.program->E[0]);
        RCache.set_Stencil(TRUE, D3DCMP_LESSEQUAL, 0x01, 0xff, 0x00);
        RCache.set_CullMode(CULL_NONE);
        RCache.set_ColorWriteEnable();
        RCache.set_Geometry(s.quad);
        ID3D11ShaderResourceView* views[2] = {copies->view[0], copies->view[1]};
        HW.pContext->PSSetShaderResources(100, 2, views); // above every slot the engine binds (painter_atmos_fixup.ps)
        RCache.Render(D3DPT_TRIANGLELIST, offset, 0, 4, 0, 2);
        ID3D11ShaderResourceView* none[2] = {nullptr, nullptr};
        HW.pContext->PSSetShaderResources(100, 2, none);
        // phase_wallmarks' state for the other slots
        RCache.set_Stencil(TRUE, D3DCMP_LESSEQUAL, 0x01, 0xff, 0x00);
        RCache.set_CullMode(CULL_CCW);
        RCache.set_ColorWriteEnable(D3DCOLORWRITEENABLE_RED | D3DCOLORWRITEENABLE_GREEN | D3DCOLORWRITEENABLE_BLUE);
    }

private:
    void off()
    {
        if (!switched)
            return;
        switched = false;
        painter_atmos_fixup_blend() = nullptr;
        painter_atmos_fixup_live() = false;
        RCache.set_Constants((R_constant_table*)nullptr);
    }
    ID3D11Texture2D* albedo = nullptr;
    Copies* copies = nullptr;
    bool switched = false;
    bool split_ = false;
};
} // namespace painter_atmos_fixup
#endif
