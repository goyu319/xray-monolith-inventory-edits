#include "stdafx.h"
#include "../Layers/xrRender/BloodNativeProfile.h"
#include "ParticlesAsyncManager.h"

#include "../Include/xrRender/ParticleCustom.h"
#include "../Include/xrRender/RenderVisual.h"
#include "../xrEngine/IGame_Persistent.h"

static CParticlesAsync Instance;

void CParticlesAsync::Play()
{
	if (DevicePtr && !Device.ParticleWorkerCallback)
		Device.ParticleWorkerCallback.bind(&CParticlesAsync::Start);

	Instance.State = stQueued;
	if (!psDeviceFlags.test(mtParticles))
	{
		Instance.Start();
	}
}

void CParticlesAsync::Start()
{
	// The worker and Wait both come here, the first one runs the frame's update
	u32 queued = stQueued;
	if (!Instance.State.compare_exchange_strong(queued, stRunning))
		return;

	// GOYU 2026-12-10: keep the main thread from clearing or erasing ps_active while this loop runs
	xrCriticalSectionGuard ps_guard(g_pGamePersistent->ps_active_lock);

	{
		PROF_EVENT("Particle Update", PROF_CAT(VFX));
        // One scope for the entire visual loop, not one clock pair per particle.
        BloodNativeProfile::Scope profileSimulation(BloodNativeProfile::Stage::ParticleSimulation);
        for (intrusive_ptr<CPS_Instance>& particle: g_pGamePersistent->ps_active)
        {
            if (particle->m_bDead)
                continue;

            Instance.UpdateParticle(particle);
        }
    }

    BloodNativeProfile::Scope profileSchedule(BloodNativeProfile::Stage::ParticleSchedule);
    PROF_EVENT("Particle Shedule", PROF_CAT(VFX));
    for (intrusive_ptr<CPS_Instance>& particle : g_pGamePersistent->ps_active)
	{
		particle->Update(Device.dwTimeDelta);
	}

    profileSchedule.Stop();
	Instance.State = stIdle;
}

void CParticlesAsync::Wait()
{
	PROF_EVENT("Particles Wait", PROF_CAT(Wait));
	// A worker that has not begun yet is not waited for
	Start();

	BloodNativeProfile::Scope profileWait(BloodNativeProfile::Stage::ParticleWait);
	xrSpinWait w;
	while (Instance.State == stRunning)
	{
		w();
	}
}

void CParticlesAsync::ForceUpdate(intrusive_ptr<CPS_Instance> Obj)
{
	if (!NeedForceUpdate())
		return;

    // Legacy synchronous forced updates are outside the worker-loop scope.
    BloodNativeProfile::Scope profileSimulation(BloodNativeProfile::Stage::ParticleSimulation);
	Instance.UpdateParticle(Obj);
}

bool CParticlesAsync::NeedForceUpdate()
{
	return Instance.State == stRunning;
}

CParticlesAsync::CParticlesAsync()
{
	if (!DevicePtr)
		return;

	if (g_dedicated_server)
		return;

    Device.ParticleWorkerCallback.bind(&CParticlesAsync::Start);
}

void CParticlesAsync::UpdateParticle(intrusive_ptr<CPS_Instance> particle) const
{
	u32 dt = Device.dwTimeGlobal - particle->dwLastTime;
	IParticleCustom* V = smart_cast<IParticleCustom*>(particle->renderable.visual);

	if (V == nullptr)
		return;

	PROF_EVENT("Particle OnFrame", PROF_CAT(VFX));
	if (particle->AdvancePacketPlayback(V, Device.dwTimeGlobal))
		return;
	V->OnFrame(dt);

	particle->dwLastTime = Device.dwTimeGlobal;
}
