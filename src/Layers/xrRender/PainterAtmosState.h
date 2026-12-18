#pragma once
// Painter V13, Atmospherics 2.69 RC8 blood decals (PainterAtmosFixup.h; painter_atmos_pbr.h in v13). Two switches the wallmark
// pass turns on for the blood decal slots of one view and off right after them:
//  * painter_atmos_fixup_blend(): every pass state takes this blend instead of its own (dx10State::Apply); nullptr = off
//  * painter_atmos_fixup_live(): the decal programs' constant painter_atmos_fixup reads (1, 0, 0, 4711.25), otherwise 0, and
//    the programs then return their plain colour and coverage instead of RC8's per-pixel threshold
#if defined(USE_DX10) || defined(USE_DX11)
inline ID3DBlendState*& painter_atmos_fixup_blend()
{
    static ID3DBlendState* blend = nullptr;
    return blend;
}
#endif
inline bool& painter_atmos_fixup_live()
{
    static bool live = false;
    return live;
}

class painter_atmos_fixup_binder_t final : public R_constant_setup
{
public:
    void setup(R_constant* C) override
    {
        if (painter_atmos_fixup_live())
            RCache.set_c(C, 1.f, 0.f, 0.f, 4711.25f);
        else
            RCache.set_c(C, 0.f, 0.f, 0.f, 0.f);
    }
};
inline R_constant_setup* painter_atmos_fixup_binder()
{
    static painter_atmos_fixup_binder_t binder;
    return &binder;
}
