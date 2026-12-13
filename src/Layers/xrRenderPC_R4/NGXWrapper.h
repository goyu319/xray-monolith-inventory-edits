#pragma once

// SSS 24 DLSS wrapper, reimplemented on native NGX (see NgxSuperResolution.h).
// The interface is the one SSS 24's renderer and console already call. Reflex and the
// PCL latency markers now come from the DLSS frame generation bridge (dx12PresentationBridge.h),
// which owns the only Streamline runtime in the process.
class SLWrapper
{
public:
    void SL_Init();
    void SL_Reflex_Init() {}

    void SL_DLSS_Init();
    void SL_DLSS_Evaluate();

    void SL_Shutdown();

    ~SLWrapper();

    int NGXpublicid = 0;
    bool SL_Available() { return m_SLInit; }
    bool SL_DLSS_Available() { return m_bDlssInit; }
    bool SL_Reflex_Available();

    // Preset/quality/resolution changes: the NGX feature is recreated on the next evaluation.
    int Update_DLSSOptions();

private:
    bool m_SLInit = false;
    bool m_bDlssInit = false;
};

extern SLWrapper g_SLWrapper;
