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

	if (!psDeviceFlags.test(mtParticles))
	{
		Instance.Start();
	}
}

void CParticlesAsync::Start()
{
	Instance.IsStarted = true;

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
	Instance.IsStarted = false;
}

void CParticlesAsync::Wait()
{
	if (psDeviceFlags.test(mtParticles))
	{
		PROF_EVENT("Particles Wait", PROF_CAT(Wait));
        BloodNativeProfile::Scope profileWait(BloodNativeProfile::Stage::ParticleWait);
        xrSpinWait w;
		while (Instance.IsStarted)
		{
            w();
		}
	}
}

void CParticlesAsync::ForceUpdate(intrusive_ptr<CPS_Instance> Obj)
{
	if (!Instance.IsStarted)
		return;

    // Legacy synchronous forced updates are outside the worker-loop scope.
    BloodNativeProfile::Scope profileSimulation(BloodNativeProfile::Stage::ParticleSimulation);
	Instance.UpdateParticle(Obj);
}

bool CParticlesAsync::NeedForceUpdate()
{
	return Instance.IsStarted;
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
