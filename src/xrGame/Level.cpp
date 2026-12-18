#include "pch_script.h"
#include "../xrCore/perf_slow_event.h"
#include "../Layers/xrRender/BloodNativeProfile.h"
#include "xrEngine/FDemoRecord.h"
#include "xrEngine/FDemoPlay.h"
#include "xrEngine/Environment.h"
#include "xrEngine/IGame_Persistent.h"
#include "ParticlesObject.h"
#include "Level.h"
#include "HUDManager.h"
#include "xrServer.h"
#include "NET_Queue.h"
#include "game_cl_base.h"
#include "entity_alive.h"
#include "ai_space.h"
#include "ai_debug.h"
#include "ShootingObject.h"
#include "GameTaskManager.h"
#include "Level_Bullet_Manager.h"
#include "script_process.h"
#include "script_engine.h"
#include "script_engine_space.h"
#include "team_base_zone.h"
#include "infoportion.h"
#include "patrol_path_storage.h"
#include "date_time.h"
#include "space_restriction_manager.h"
#include "seniority_hierarchy_holder.h"
#include "space_restrictor.h"
#include "client_spawn_manager.h"
#include "autosave_manager.h"
#include "ClimableObject.h"
#include "level_graph.h"
#include "mt_config.h"
#include "phcommander.h"
#include "map_manager.h"
#include "xrEngine/CameraManager.h"
#include "level_sounds.h"
#include "car.h"
#include "trade_parameters.h"
#include "game_cl_base_weapon_usage_statistic.h"
#include "MainMenu.h"
#include "xrEngine/XR_IOConsole.h"
#include "actor.h"
#include "player_hud.h"
#include "first_person_transform.h"
#include "UI/UIGameTutorial.h"
#include "file_transfer.h"
#include "message_filter.h"
#include "demoplay_control.h"
#include "demoinfo.h"
#include "CustomDetector.h"
#include "xrPhysics/IPHWorld.h"
#include "xrPhysics/console_vars.h"
#include "../xrEngine/device.h"

#include "UIGameCustom.h"
#include "ui/UIPdaWnd.h"
#include "UICursor.h"
#include "debug_renderer.h"
#include "LevelDebugScript.h"
#include "script_attachment_manager.h"
#include "script_light_inline.h"

#include "alife_simulator.h"
#include "alife_object_registry.h"

#ifdef DEBUG
#include "level_debug.h"
#include "ai/stalker/ai_stalker.h"
#include "PhysicObject.h"
#include "PHDebug.h"
#include "debug_text_tree.h"
#endif
#include "hud_model_prefetch.h"
#include "painter_stream/NativeStream.h"
namespace painter_gut_spill { void update_live(); }
#include "painter_stream/PrefetchWait.h"
#include "../xrEngine/PainterLifetimeCookie.h"
#include "PainterBurnHost.h"
#include <atomic>
#include <process.h>
extern BOOL mt_Scheduler;
extern ENGINE_API bool g_dedicated_server;
extern ENGINE_API BOOL	g_bootComplete;
extern CUISequencer* g_tutorial;
extern CUISequencer* g_tutorial2;

float g_cl_lvInterp = 0.1;
u32 lvInterpSteps = 0;

#ifdef SPAWN_ANTIFREEZE
BOOL spawn_antifreeze = TRUE;
// GOYU: Painter (BloodEngine) native spawn stream - holds ordinary spawn/event packets across frames. 0 = stock
// spawn processing (read when a level is created, i.e. on the next load).
BOOL painter_spawn_stream = TRUE;
BOOL spawn_antifreeze_debug = FALSE;
static HANDLE prefetch_thread_signal;

static void unpausePrefetchThreadSignal()
{
	//if (spawn_antifreeze_debug) Msg("prefetch_thread_signal Set");
	SetEvent(prefetch_thread_signal);
}

static void pausePrefetchThreadSignal()
{
	//if (spawn_antifreeze_debug) Msg("prefetch_thread_signal Reset");
	ResetEvent(prefetch_thread_signal);
}

static void closePrefetchThreadSignal()
{
	if (spawn_antifreeze_debug) Msg("prefetch_thread_signal Close");
	CloseHandle(prefetch_thread_signal);
}

static void createPrefetchThreadSignal()
{
	if (spawn_antifreeze_debug) Msg("prefetch_thread_signal CreateEvent");
	prefetch_thread_signal = CreateEvent(nullptr, TRUE, FALSE, nullptr);
}

struct spawn_and_prefetch_events
{
	NET_Queue_Event* spawn_events = nullptr;
    spawn_events_data_map* spawn_events_data = nullptr;
    prefetch_event_queue* prefetch_events = nullptr;
    models_set* prefetched_models = nullptr;
    std::atomic<bool>* closeSignal = nullptr;
    xrSRWLock* prefetch_lock = nullptr;
};

u16	GetSpawnInfo(NET_Packet& P, u16& parent_id, shared_str& section)
{
    u16 dummy16, id;
    P.r_begin(dummy16);

    shared_str s_name;
    P.r_stringZ(s_name);
    section = s_name;

    string256 temp;
    P.r_stringZ(temp);

    u8 temp_gt, s_RP;
    Fvector o_Position, o_Angle;
    u16 RespawnTime;
    P.r_u8(temp_gt/*s_gameid*/);
    P.r_u8(s_RP);
    P.r_vec3(o_Position);
    P.r_vec3(o_Angle);
    P.r_u16(RespawnTime);
    P.r_u16(id);
    P.r_u16(parent_id);

    P.r_pos = 0;
    return id;
}
#endif
//-AVO

// Define a helper struct to hold the heavy data
struct ProcessNetPacket : public intrusive_base_nonatomic
{
    NET_Packet P;
};

struct ProcessGameEventsData : ProcessNetPacket
{
    prefetch_event E;
    NET_Packet PRespond;
};

namespace crash_saving {
    extern void(*save_impl)();
    static bool g_isSaving = false;
    int saveCountMax = 10;

    void _save_impl()
    {
        if (g_isSaving) return;
        if (saveCountMax <= 0) return;

        int saveCount = -1;
        g_isSaving = true;
        auto data = make_intrusive<ProcessNetPacket>();
        NET_Packet& net_packet = data->P;
        net_packet.w_begin(M_SAVE_GAME);

        xr_string path = "fatal_ctd_save_";
        xr_string path_mask(path);
        xr_string path_ext = ".scop";
        path_mask.append("*").append(path_ext);

        FS_FileSet fset_temp;
        FS.file_list(fset_temp, "$game_saves$", FS_ListFiles | FS_RootOnly, path_mask.c_str());

        xr_vector<FS_File> fset;
        for (auto& file : fset_temp)
        {
            fset.push_back(file);
        }
        struct {
            bool operator()(FS_File& a, FS_File& b) {
                return a.time_write > b.time_write;
            }
        } sortFilesDesc;
        std::sort(fset.begin(), fset.end(), sortFilesDesc);

        //Msg("save mask %s", path_mask.c_str());

        for (auto& file : fset)
        {
            string128 name;
            xr_strcpy(name, sizeof(name), file.name.c_str());
            xr_string name_string(name);
            name_string.erase(name_string.length() - path_ext.length());

            //Msg("found save file %s, save_name %s", name, name_string.c_str());

            try {
                //Msg("save number %s", name_string.substr(path.length()).c_str());
                int name_count = std::stoi(name_string.substr(path.length()).c_str());
                saveCount = name_count;
                break;
            }
            catch (...) {
                Msg("!error getting save number from %s", name);
            }
        }

        saveCount++;
        if (saveCount >= saveCountMax) {
            saveCount = 0;
        }

        path.append(std::to_string(saveCount));
        net_packet.w_stringZ(path.c_str());
        net_packet.w_u8(1);
        CLevel& level = Level();
        if (&level != nullptr)
        {
            level.Send(net_packet, net_flags(1));
        }

    }
}

CLevel::CLevel() :
    IPureClient(Device.GetTimerGlobal())
#ifdef PROFILE_CRITICAL_SECTIONS
    , DemoCS(MUTEX_PROFILE_ID(DemoCS))
#endif
{
    PROF_EVENT("CLevel::CLevel", PROF_CAT(Scene));
    static std::atomic<std::uint64_t> next_world{0};
    m_painter_world_cookie=painter_lifetime::allocate(next_world);
    R_ASSERT2(m_painter_world_cookie,"Native world cookie exhausted");
    m_painter_spawn_stream=painter_spawn_stream?xr_new<painter_stream::NativeStream>(*this):nullptr;
    Msg("[GOYU] painter_spawn_stream=%d", int(painter_spawn_stream));
    g_bDebugEvents = Core.ParamsData.test(ECoreParams::debug_ge);
    game_events = xr_new<NET_Queue_Event>();
    game_events->painter_capture_context=m_painter_spawn_stream;
    game_events->painter_capture=m_painter_spawn_stream?&painter_stream::NativeStream::Capture:nullptr;

    eChangeRP = Engine.Event.Handler_Attach("LEVEL:ChangeRP", this);
    eDemoPlay = Engine.Event.Handler_Attach("LEVEL:PlayDEMO", this);
    eChangeTrack = Engine.Event.Handler_Attach("LEVEL:PlayMusic", this);
    eEnvironment = Engine.Event.Handler_Attach("LEVEL:Environment", this);
    eEntitySpawn = Engine.Event.Handler_Attach("LEVEL:spawn", this);
    m_pBulletManager = xr_new<CBulletManager>();
    if (!g_dedicated_server)
    {
        m_map_manager = xr_new<CMapManager>();
        m_game_task_manager = xr_new<CGameTaskManager>();
    }
    m_dwDeltaUpdate = u32(fixed_step * 1000);
    m_seniority_hierarchy_holder = xr_new<CSeniorityHierarchyHolder>();
    if (!g_dedicated_server)
    {
        m_level_sound_manager = xr_new<CLevelSoundManager>();
        m_space_restriction_manager = xr_new<CSpaceRestrictionManager>();
        m_client_spawn_manager = xr_new<CClientSpawnManager>();
        m_autosave_manager = xr_new<CAutosaveManager>();
        m_debug_renderer = xr_new<CDebugRenderer>();
#ifdef DEBUG
        m_level_debug = xr_new<CLevelDebug>();
#endif
    }
    m_ph_commander = xr_new<CPHCommander>();
    m_ph_commander_scripts = xr_new<CPHCommander>();
    pObjects4CrPr.clear();
    pActors4CrPr.clear();
    g_player_hud = xr_new<player_hud>();
    g_player_hud->load_default();

#ifdef SPAWN_ANTIFREEZE
    spawn_events = xr_new<NET_Queue_Event>();
    spawn_events_data = xr_new<spawn_events_data_map>();
    prefetch_events = xr_new<prefetch_event_queue>();
    prefetched_models = xr_new<models_set>();
    auto events = new spawn_and_prefetch_events({ spawn_events, spawn_events_data, prefetch_events, prefetched_models, &closeSignal, &prefetch_lock });
    createPrefetchThreadSignal();
    // Preserve native thread initialization, but retain a genuine join handle.
    Debug._initialize(false);
    auto entry=[](void* context)->unsigned {
        thread_name("Pre-Spawn Prefetcher Thread");_initialize_cpu_thread();
        PROF_THREAD("Pre-Spawn Prefetcher Thread");
        ProcessPrefetchEvents(context);return 0;
    };
    m_painter_prefetch_thread=reinterpret_cast<void*>(_beginthreadex(nullptr,0,entry,events,0,nullptr));
    R_ASSERT2(m_painter_prefetch_thread,"Cannot start native spawn prefetch worker");
    Msg("CLevel::CLevel() Spawn Antifreeze initialized");
#endif

    Msg("%s", Core.Params);
    //crash_saving::save_impl = crash_saving::_save_impl; // CLevel ready, we can save now
}

extern CAI_Space* g_ai_space;

// GOYU memdiag (2026-12-08): one line of where the process memory sits, at level destroy and every 30 s in game.
// A save loaded mid-game nearly doubled the private bytes (15 GB -> 30-36 GB, paging, 3 fps, scheduler crashes).
u64 GoyuPainterResidentAssetBytes(u32* count); // PainterVoxelLive_impl.h
#include <psapi.h>
#pragma comment(lib, "psapi.lib")
void GoyuMemDiag(const char* tag)
{
    PROCESS_MEMORY_COUNTERS_EX pmc{};
    pmc.cb = sizeof(pmc);
    GetProcessMemoryInfo(GetCurrentProcess(), (PROCESS_MEMORY_COUNTERS*)&pmc, sizeof(pmc));
    u64 tex = 0, staging = 0;
    u32 tex_count = 0, staging_count = 0;
    if (Device.m_pRender)
        Device.m_pRender->ResourcesGetTextureBytes(tex, staging, tex_count, staging_count);
    int lua_kb = -1;
    if (ai().script_engine().lua())
        lua_kb = lua_gc(ai().script_engine().lua(), LUA_GCCOUNT, 0);
    const u32 client_objects = g_pGameLevel ? Level().Objects.o_count() : 0;
    const u32 alife_objects = ai().get_alife() ? u32(ai().alife().objects().objects().size()) : 0;
    u32 painter_count = 0;
    const u64 painter = GoyuPainterResidentAssetBytes(&painter_count);
    const u64 mb = 1024ull * 1024ull;
    Msg("[GOYU memdiag] %s private=%llu MB working_set=%llu MB | textures=%u (%llu MB) staging=%u (%llu MB) | lua=%d MB | client_objects=%u alife_objects=%u | painter_assets=%u (%llu MB)",
        tag, u64(pmc.PrivateUsage) / mb, u64(pmc.WorkingSetSize) / mb, tex_count, tex / mb, staging_count, staging / mb,
        lua_kb < 0 ? -1 : lua_kb / 1024, client_objects, alife_objects, painter_count, painter / mb);
}

CLevel::~CLevel()
{
    GoyuMemDiag("level_destroy_begin");
    PROF_EVENT("CLevel::~CLevel");
    painter_burn_host::releaseWorld(PainterWorldCookie());
    PainterStopSpawnPrefetch();
    PainterRetireSpawnStream();
    xr_delete(m_painter_spawn_stream);
    //crash_saving::save_impl = nullptr; // CLevel not available, disable crash save
    FirstPerson::Reset();
    hud_model_prefetch_wait();
    xr_delete(g_player_hud);
    delete_data(m_script_attachments);
    delete_data(hud_zones_list);
    hud_zones_list = nullptr;
    Msg("- Destroying level");
    Engine.Event.Handler_Detach(eEntitySpawn, this);
    Engine.Event.Handler_Detach(eEnvironment, this);
    Engine.Event.Handler_Detach(eChangeTrack, this);
    Engine.Event.Handler_Detach(eDemoPlay, this);
    Engine.Event.Handler_Detach(eChangeRP, this);
    if (physics_world())
    {
        destroy_physics_world();
        xr_delete(m_ph_commander_physics_worldstep);
    }
    // destroy PSs
    for (POIt p_it = m_StaticParticles.begin(); m_StaticParticles.end() != p_it; ++p_it)
        Particles::Details::Destroy(*p_it);
    m_StaticParticles.clear();
    // Unload sounds
    // unload prefetched sounds
    sound_registry.clear();
    // unload static sounds
    for (u32 i = 0; i < static_Sounds.size(); ++i)
    {
        static_Sounds[i]->destroy();
        xr_delete(static_Sounds[i]);
    }
    static_Sounds.clear();
    xr_delete(m_level_sound_manager);
    xr_delete(m_space_restriction_manager);
    xr_delete(m_seniority_hierarchy_holder);
    xr_delete(m_client_spawn_manager);
    xr_delete(m_autosave_manager);
    xr_delete(m_debug_renderer);
    delete_data(m_debug_render_queue);
    delete_data(m_debug_render_queue_immediate);
    if (!g_dedicated_server)
        ai().script_engine().remove_script_process(ScriptEngine::eScriptProcessorLevel);
    xr_delete(game);
    xr_delete(game_events);

#ifdef SPAWN_ANTIFREEZE
    // The prefetch thread loads models and writes to these queues. PainterStopSpawnPrefetch() at the top of the
    // destructor stopped it and joined it before any queue, renderer or world data was freed: it used to go on
    // loading models while the level and the model pool were torn down, which corrupted the heap on a quit
    // shortly after a load.
    xr_delete(spawn_events);
    xr_delete(spawn_events_data);
    xr_delete(prefetch_events);
    xr_delete(prefetched_models);
    // Worker was joined before any queue, renderer or world data was freed.
#endif

    xr_delete(m_pBulletManager);
    xr_delete(pStatGraphR);
    xr_delete(pStatGraphS);
    xr_delete(m_ph_commander);
    xr_delete(m_ph_commander_scripts);
    pObjects4CrPr.clear();
    pActors4CrPr.clear();
    ai().unload();
#ifdef DEBUG
    xr_delete(m_level_debug);
#endif
    xr_delete(m_map_manager);
    delete_data(m_game_task_manager);
    // here we clean default trade params
    // because they should be new for each saved/loaded game
    // and I didn't find better place to put this code in
    // XXX nitrocaster: find better place for this clean()
    CTradeParameters::clean();
    if (g_tutorial && g_tutorial->m_pStoredInputReceiver == this)
        g_tutorial->m_pStoredInputReceiver = nullptr;
    if (g_tutorial2 && g_tutorial2->m_pStoredInputReceiver == this)
        g_tutorial2->m_pStoredInputReceiver = nullptr;
    if (IsDemoPlay())
    {
        StopPlayDemo();
        if (m_reader)
        {
            FS.r_close(m_reader);
            m_reader = nullptr;
        }
    }
    xr_delete(m_msg_filter);
    xr_delete(m_demoplay_control);
    xr_delete(m_demo_info);
    if (IsDemoSave())
    {
        StopSaveDemo();
    }
    deinit_compression();
    GoyuMemDiag("level_destroy_end");
}

shared_str CLevel::name() const
{
    return map_data.m_name;
}

void CLevel::GetLevelInfo(CServerInfo* si)
{
    if (Server && game)
    {
        Server->GetServerInfo(si);
    }
}

void CLevel::PrefetchSound(LPCSTR name)
{
    // preprocess sound name
    string_path tmp;
    xr_strcpy(tmp, name);
    xr_strlwr(tmp);
    if (strext(tmp))
        *strext(tmp) = 0;
    shared_str snd_name = tmp;
    // find in registry
    SoundRegistryMapIt it = sound_registry.find(snd_name);
    // if find failed - preload sound
    if (it == sound_registry.end())
        sound_registry[snd_name].create(snd_name.c_str(), st_Effect, sg_SourceType);
}

// Game interface ////////////////////////////////////////////////////
int CLevel::get_RPID(LPCSTR /**name/**/)
{
    /*
    // Gain access to string
    LPCSTR	params = pLevel->r_string("respawn_point",name);
    if (0==params)	return -1;

    // Read data
    Fvector4	pos;
    int			team;
    sscanf		(params,"%f,%f,%f,%d,%f",&pos.x,&pos.y,&pos.z,&team,&pos.w); pos.y += 0.1f;

    // Search respawn point
    svector<Fvector4,maxRP>	&rp = Level().get_team(team).RespawnPoints;
    for (int i=0; i<(int)(rp.size()); ++i)
    if (pos.similar(rp[i],EPS_L))	return i;
    */
    return -1;
}

bool g_bDebugEvents = false;

void CLevel::cl_Process_Event(u16 dest, u16 type, NET_Packet& P)
{
    // Msg("--- event[%d] for [%d]",type,dest);
    CObject* O = Objects.net_Find(dest);
    if (0 == O)
    {
#ifdef DEBUG
        Msg("* WARNING: c_EVENT[%d] to [%d]: unknown dest", type, dest);
#endif
        return;
    }
    CGameObject* GO = smart_cast<CGameObject*>(O);
    if (!GO)
    {
#ifndef MASTER_GOLD
        Msg("! ERROR: c_EVENT[%d] : non-game-object", dest);
#endif
        return;
    }
    if (type != GE_DESTROY_REJECT)
    {
        if (type == GE_DESTROY)
        {
            Game().OnDestroy(GO);
        }
        GO->OnEvent(P, type);
    }
    else
    {
        // handle GE_DESTROY_REJECT here
        u32 pos = P.r_tell();
        u16 id = P.r_u16();
        P.r_seek(pos);
        bool ok = true;
        CObject* D = Objects.net_Find(id);
        if (0 == D)
        {
#ifndef MASTER_GOLD
            Msg("! ERROR: c_EVENT[%d] : unknown dest", id);
#endif
            ok = false;
        }
        CGameObject* GD = smart_cast<CGameObject*>(D);
        if (!GD)
        {
#ifndef MASTER_GOLD
            Msg("! ERROR: c_EVENT[%d] : non-game-object", id);
#endif
            ok = false;
        }
        GO->OnEvent(P, GE_OWNERSHIP_REJECT);
        if (ok)
        {
            Game().OnDestroy(GD);
            GD->OnEvent(P, GE_DESTROY);
        }
    }
}

//AVO: used by SPAWN_ANTIFREEZE (by alpet, edited by demonized)
#ifdef SPAWN_ANTIFREEZE
bool CLevel::PostponedSpawnFind(u16 id, const NET_Event& E) const
{
    auto data = make_intrusive<ProcessNetPacket>();
    NET_Packet& P = data->P;
    E.implication(P);
    return PostponedSpawnFind(id, P);
}

bool CLevel::PostponedSpawnFind(u16 id, NET_Packet& P) const
{
    u16 parent_id;
    shared_str section;
    return id == GetSpawnInfo(P, parent_id, section);
}

bool CLevel::PostponedSpawn(u16 id)
{
    PROF_EVENT("ProcessGameEvents PostponedSpawn", PROF_CAT(GameLogic));

    const bool painter_pending=m_painter_spawn_stream&&m_painter_spawn_stream->Pending(id);
    xrSRWLockGuard g(prefetch_lock, true);
    auto queue = prefetch_events;
    auto it = std::find_if(queue->begin(), queue->end(), [id, this](prefetch_event& E) { return PostponedSpawnFind(id, E.p); });

    auto& queue2 = spawn_events->queue;
    auto it2 = std::find_if(queue2.begin(), queue2.end(), [id, this](const NET_Event& E) { return PostponedSpawnFind(id, E); });
    return it != queue->end() || it2 != queue2.end() || painter_pending;
}

int CLevel::GetSpawnEventPriority(const NET_Event& e) const
{
    if (e.ID == M_EVENT)
        return 0;

    if (e.ID == M_SPAWN) {
        auto data = make_intrusive<ProcessNetPacket>();
        NET_Packet& P = data->P;
        e.implication(P);

        u16 parent_id = 0;
        shared_str section;
        GetSpawnInfo(P, parent_id, section);
        if (parent_id < 0xFFFF)
            return 1;

        return 2;
    }

    return 0;
}

// Stable sort by descending priority. Each priority is parsed once: a deferred spawn burst stays
// queued for several frames and this runs every frame, so comparator parsing would cost milliseconds.
void CLevel::SortSpawnEventsQueue()
{
    xrSRWLockGuard g(prefetch_lock);
    auto& queue = spawn_events->queue;
    xr_vector<std::pair<int, u32>> order;
    order.reserve(queue.size());
    for (u32 i = 0; i < queue.size(); ++i)
        order.emplace_back(GetSpawnEventPriority(queue[i]), i);
    std::stable_sort(order.begin(), order.end(), [](const auto& a, const auto& b) { return a.first > b.first; });
    xr_vector<NET_Event> sorted;
    sorted.reserve(queue.size());
    for (const auto& o : order)
        sorted.push_back(std::move(queue[o.second]));
    queue.swap(sorted);
}

void CLevel::ProcessPrefetchEvents(void* args)
{
    auto events = reinterpret_cast<spawn_and_prefetch_events*>(args);
    auto spawn_events = events->spawn_events;
    auto spawn_events_data = events->spawn_events_data;
    auto prefetch_events = events->prefetch_events;
    auto prefetched_models = events->prefetched_models;
    auto closeSignal = events->closeSignal;
    auto prefetch_lock = events->prefetch_lock;

    while (true)
    {
        const auto state=painter_stream::WaitForPrefetch(*closeSignal,prefetch_thread_signal);
        R_ASSERT2(state!=painter_stream::PrefetchWait::Failed,"Native prefetch wait failed");
        if (state==painter_stream::PrefetchWait::Stopped)
        {
            if (spawn_antifreeze_debug) Msg("[ProcessPrefetchEvents] closeSignal received, destroying thread");
            closePrefetchThreadSignal();
            delete events;
            return;
        }

        {
            xrSRWLockGuard g(prefetch_lock, true);
            if (prefetch_events->empty())
            {
                if (spawn_antifreeze_debug) Msg("[ProcessPrefetchEvents] called, but prefetch_events queue is empty");
                pausePrefetchThreadSignal();
                continue;
            }
        }

        PROF_EVENT("ProcessPrefetchEvents", PROF_CAT(Streaming))
            prefetch_event_queue saved_prefetch_events;
        {
            xrSRWLockGuard g(prefetch_lock);
            if (spawn_antifreeze_debug) Msg("[ProcessPrefetchEvents] started, queue size %d", prefetch_events->size());
            saved_prefetch_events.swap(*prefetch_events); // move the events to temp queue, so we can continue processing prefetch_events in the main thread
            pausePrefetchThreadSignal();
        }

        for (const auto& E : saved_prefetch_events)
        {
            for (const auto& model : E.models)
            {
                if (*closeSignal)
                    break; // the level is closing, load nothing more
                bool not_prefetched = false;

                {
                    xrSRWLockGuard g(prefetch_lock, true);
                    not_prefetched = prefetched_models->find(model) == prefetched_models->end();
                }

                if (not_prefetched)
                {
                    if (spawn_antifreeze_debug) Msg("[ProcessPrefetchEvents] Prefetching model '%s' for spawn event", model.c_str());
                    ::Render->models_PrefetchOne(model.c_str(), false);

                    {
                        xrSRWLockGuard g(prefetch_lock);
                        prefetched_models->insert(model); // add model to prefetched models set to avoid double prefetching
                    }
                }
            }
            for (const auto& model : E.hud_models)
            {
                hud_model_load(model.c_str()); // returns at once when the base is already registered
            }
        }

        if (*closeSignal)
            continue; // back to the top, which sees the close signal (it stays set) and leaves

        {
            xrSRWLockGuard g(prefetch_lock);
            for (auto& E : saved_prefetch_events)
            {
                spawn_events->insert(E.p); // reinsert the event to spawn_events queue for further processing
                spawn_events->queue.back().painter_stamp=E.painter_stamp;
                spawn_events->queue.back().painter_prefetched=true;
                spawn_events->queue.back().painter_had_alife_object=E.hasAlifeObject;
                spawn_events_data->emplace(E.id, E); // store the prefetch event data for later use in ProcessSpawnEvents
            }

            if (spawn_antifreeze_debug) Msg("[ProcessPrefetchEvents] finished, spawn_events queue size %d", spawn_events->queue.size());
        }
    }
}

// demonized: If called manually, be aware of ProcessPrefetchEvents thread, which may modify spawn_events queue at the same time, maybe fix later
bool CLevel::PainterDispatchSpawn(const NET_Event& E)
{
		auto data = make_intrusive<ProcessNetPacket>();
		u16 ID, dest, type;
		NET_Packet& P = data->P;
		ID = E.ID;
		dest = E.destination;
		type = E.type;
		E.implication(P);

		u16 parent_id;
		shared_str section;
		u16 obj_id = GetSpawnInfo(P, parent_id, section);

		// Parent left the level while this spawn waited, so the item would drop where the parent stood
		if (parent_id != 0xffff)
		{
			CObject* parent = Objects.net_Find(parent_id);
			if (!parent || parent->getDestroy())
				return false;
		}

		// The same object can be queued twice when it went online, offline and online again while
		// its first spawn still waited. A second copy fails in net_Spawn and its clean-up then
		// frees the first copy's data (heap corruption). Wait for a pending destroy, else skip.
		if (obj_id != 0xffff)
		{
			if (CObject* present = Objects.net_Find(obj_id))
			{
				if (present->getDestroy())
				{
					// GOYU 2026-12-11: Painter dispatches one event at a time; put the spawn back in the queue (retried next frame)
					xrSRWLockGuard g(prefetch_lock);
					spawn_events->queue.push_back(E);
				}
				else
					Msg("* spawn of [%s][%d] skipped: the object is already on the level", section.c_str(), obj_id);
				return false;
			}
		}

		if (spawn_antifreeze_debug) Msg("[ProcessSpawnEvents] spawning section %s, obj_id %d, parent_id %d, event_id %d", section.c_str(), obj_id, parent_id, dest);

		// demonized: If item is II_BOLT class - go through anyway
		if (pSettings->line_exist(section.c_str(), "class") && strstr(pSettings->r_string(section.c_str(), "class"), "II_BOLT") != nullptr)
		{
			// demonized: this is a sin, but its an easy way
			goto spawn;
		}

		// smoke 45eea30a2: gone from the server while its spawn waited: its destroy event found no client object, so this
		// one would never be destroyed, and its net export breaks the server when the ID goes to another object.
		if (Server)
		{
			const CSE_Abstract* entity = Server->ID_to_entity(obj_id);
			if (!entity || entity->s_name != section)
			{
				if (spawn_antifreeze_debug) Msg("![ProcessSpawnEvents] server entity gone or replaced, do not spawn, section %s, obj_id %d", section.c_str(), obj_id);
				return false;
			}
		}

        // Preserve the original prefetch-time ALife membership and online
        // filter independently of whether an additional lifetime witness exists.
        if(E.painter_prefetched&&E.painter_had_alife_object){
            auto* object=ai().alife().objects().object(obj_id);
            if(!object||!object->m_bOnline)return false;
        }
        if(E.painter_stamp.authenticated){
            auto* current=Server?Server->ID_to_entity(obj_id):nullptr;
            if(!current||current->PainterBirthCookie()!=E.painter_stamp.owner.server_birth)return false;
        }

		// If there is a parent of this object, check if its still in alife
		if (E.painter_prefetched&&parent_id != 0xffff)
		{
			auto parent_obj = ai().alife().objects().object(parent_id);
			if (!parent_obj || !parent_obj->m_bOnline)
			{
				if (spawn_antifreeze_debug) Msg("![ProcessSpawnEvents] parent object is not in alife, do not spawn, section %s, obj_id %d, parent_id %d, event_id %d", section.c_str(), obj_id, parent_id, dest);
				return false;
			}
		}

	spawn:
		u16 dummy16;
		P.r_begin(dummy16);
		cl_Process_Spawn(P);
        return true;
}

void CLevel::ProcessSpawnEvents()
{
    PROF_EVENT("ProcessSpawnEvents", PROF_CAT(GameLogic));
    xr_vector<NET_Event> events;
    {
        xrSRWLockGuard guard(prefetch_lock);
        events.swap(spawn_events->queue);
        spawn_events_data->clear();
    }
    // GOYU (from smoke v0.7.8): in play, spread a burst over frames. One stalker with its script binder costs
    // about 13 ms, and A-Life often brings a squad online at once. The queue order (parentless objects first, then
    // their items) is kept, so an item never runs before its deferred parent. Loading screens spawn everything at
    // once. Painter's admission still decides each event that does run.
    const bool spread = !Device.dwPrecacheFrame && !load_screen_renderer.b_registered;
    CTimer budget;
    budget.Start();
    size_t next = 0;
    for(; next < events.size(); ++next){
        if (spread && next && budget.GetElapsed_ms_f() > 4.f)
            break;
        auto& event = events[next];
        const auto result=m_painter_spawn_stream?m_painter_spawn_stream->Admit(event,true):painter_stream::Admission::Forward;
        if(result==painter_stream::Admission::Held)continue;
        if(result==painter_stream::Admission::Retry){
            xrSRWLockGuard guard(prefetch_lock);spawn_events->queue.push_back(std::move(event));continue;
        }
        if(PainterDispatchSpawn(event)&&m_painter_spawn_stream)m_painter_spawn_stream->SpawnApplied(event);
    }
    deferred_spawn_ids.clear();
    if (next < events.size())
    {
        // the M_EVENTs of objects that have not spawned yet wait for them (ProcessGameEvents)
        for (size_t i = next; i < events.size(); ++i)
        {
            NET_Packet P;
            events[i].implication(P);
            u16 parent_id;
            shared_str section;
            deferred_spawn_ids.push_back(GetSpawnInfo(P, parent_id, section));
        }
        std::sort(deferred_spawn_ids.begin(), deferred_spawn_ids.end());
        xrSRWLockGuard guard(prefetch_lock);
        auto& queue = spawn_events->queue;
        queue.insert(queue.begin(), std::make_move_iterator(events.begin() + next),
            std::make_move_iterator(events.end()));
    }
}

#endif

void CLevel::ProcessGameEvents()
{
	PROF_EVENT("ProcessGameEvents", PROF_CAT(GameLogic));

	xr_vector<NET_Event> events_to_process;
	xr_vector<prefetch_event> events_to_prefetch;
	{
		xrSRWLockGuard g(prefetch_lock);
		if (!game_events->queue.empty())
		{
			events_to_process.swap(game_events->queue);
		}
	}
#ifdef SPAWN_ANTIFREEZE
	// events for an object whose spawn was deferred run after it spawns, in their original order
	xr_vector<NET_Event> events_to_postpone;
#endif

	// Game events
	{
		for (auto it = events_to_process.begin(); it != events_to_process.end(); )
		{
			PROF_EVENT("ProcessGameEvents game_events queue", PROF_CAT(GameLogic));
			NET_Event& painter_event=*it;
			u16 ID = it->ID;
			u16 dest = it->destination;
			u16 type = it->type;

			auto data = make_intrusive<ProcessGameEventsData>();
			auto& P = data->P;
			it->implication(P);
#ifdef SPAWN_ANTIFREEZE
			// an event for an object whose spawn was deferred to a later frame runs after it spawns, in order
			if (!deferred_spawn_ids.empty() && M_EVENT == ID &&
				std::binary_search(deferred_spawn_ids.begin(), deferred_spawn_ids.end(), dest))
			{
				events_to_postpone.push_back(*it);
				it++;
				continue;
			}
#endif

            if(m_painter_spawn_stream&&(ID==M_EVENT||(ID==M_SPAWN&&!m_painter_spawn_stream->Ordinary(painter_event)))){
                const auto admission=m_painter_spawn_stream->Admit(painter_event,false);
                if(admission!=painter_stream::Admission::Forward){
                    if(admission==painter_stream::Admission::Retry){xrSRWLockGuard guard(prefetch_lock);game_events->queue.push_back(std::move(painter_event));}
                    ++it;continue;
                }
            }
//AVO: spawn antifreeze implementation, originally by alpet, reritten by demonized
#ifdef SPAWN_ANTIFREEZE
			// An item created straight into the inventory of an object already on the level (a script's alife():clone_weapon +
			// register, or alife_create with a parent) takes demonized's postponed spawn again, as on the stock exe. GAMMA's
			// scope attach / detach replaces the weapon this way: the new weapon is sent first, the old one's reject / destroy
			// right after it. Postponed, the old weapon leaves its slot first and CInventory::Take puts the new one into the
			// free slot; spawned at once it found the slot taken and went to the backpack. NPCs coming into range, parentless
			// spawns and spawns the stream holds for a waiting object (Admit above) are unchanged.
			bool painter_inventory_spawn = false;
			if (M_SPAWN == ID && m_painter_spawn_stream && !m_painter_spawn_stream->Ordinary(painter_event))
			{
				u16 painter_parent_id;
				shared_str painter_section;
				GetSpawnInfo(P, painter_parent_id, painter_section);
				if (painter_parent_id != 0xffff)
				{
					CObject* painter_parent = Objects.net_Find(painter_parent_id);
					painter_inventory_spawn = painter_parent && !painter_parent->getDestroy();
				}
			}
			if (spawn_antifreeze && g_bootComplete&&(!m_painter_spawn_stream||m_painter_spawn_stream->Ordinary(painter_event)||painter_inventory_spawn))
			{
				// Postpone M_EVENT for postponed spawns
				//if (M_EVENT == ID && PostponedSpawn(dest))
				//{
				//	game_events->insert(P);
				//	Msg("[ProcessGameEvents] postponed M_EVENT, object in prefetch queue: obj_id %d", dest);
				//	it = game_events->queue.erase(it); // remove current event
				//	continue;
				//}

				// add to prefetch_events queue for postponed spawn
				if (M_SPAWN == ID)
				{
					PROF_EVENT("ProcessGameEvents M_SPAWN", PROF_CAT(GameLogic));

					u16 parent_id;
					shared_str section;
					u16 obj_id = GetSpawnInfo(P, parent_id, section);

					static auto isValidToPrefetch = [](u16 parent_id, shared_str& section, u16 obj_id, NET_Packet& P) {
						if (pSettings->line_exist("spawn_antifreeze_ignore", section))
						{
							return false;
						}
						// Severed body parts spawned by the engine (name_replace painter_damaged_*): their visual is the
						// NPC's own, already resident; a prefetch would only park them one more frame. The name follows
						// the section in the spawn packet (CSE_Abstract::Spawn_Read); the read position is restored.
						{
							const u32 saved_pos = P.r_pos; u16 header; P.r_begin(header);
							shared_str spawn_section; P.r_stringZ(spawn_section); string256 spawn_name; P.r_stringZ(spawn_name);
							P.r_pos = saved_pos;
							if (!strncmp(spawn_name, "painter_damaged_", 16))
								return false;
						}

						bool valid = true;

						if (pSettings->line_exist(section.c_str(), "class"))
						{
							auto c = pSettings->r_string(section.c_str(), "class");

							// Do not prefetch fake missiles of a weapon
							valid &= strstr(c, "G_RPG7") == nullptr;
							valid &= strstr(c, "G_FAKE") == nullptr;

							// Do not prefetch helicopters
							valid &= strstr(c, "C_HLCP") == nullptr;
						}

						return valid;
					};

					if (isValidToPrefetch(parent_id, section, obj_id, P))
					{
						models_set models;

						static auto safe_insert = [](models_set& models, LPCSTR model) {
							if (model)
							{
								string_path modelWithoutExtension;
								xr_strcpy(modelWithoutExtension, model);
								xr_strlwr(modelWithoutExtension);
								if (strext(modelWithoutExtension)) *strext(modelWithoutExtension) = 0;

								if (xr_strcmp(modelWithoutExtension, "") != 0 && xr_strcmp(modelWithoutExtension, ".ogf") != 0)
									models.insert(modelWithoutExtension);
							}
						};

						// Insert visual from ltx
						if (pSettings->line_exist(section, "visual"))
						{
							safe_insert(models, pSettings->r_string(section, "visual"));
						}

						// Corpse visual
						/*if (pSettings->line_exist(section, "corpse_visual"))
						{
							safe_insert(models, pSettings->r_string(section, "corpse_visual"));
						}*/

						// Bloodsucker visual
						/*if (pSettings->line_exist(section, "Predator_Visual"))
						{
							safe_insert(models, pSettings->r_string(section, "Predator_Visual"));
						}*/

						auto obj = ai().alife().objects().object(obj_id);

						// Actual visual from alife object
						if (obj && obj->visual())
						{
							safe_insert(models, obj->visual()->get_visual());
						}

						// First-person model of an item spawned into the actor's inventory
						models_set hud_models;
						if (Actor() && parent_id == Actor()->ID())
							safe_insert(hud_models, hud_model_of(section));

						if (!models.empty())
						{
							auto& E = data->E;
							E.p = P;
							E.models = models;
							E.hud_models = hud_models;
                            E.id = obj_id;
                            E.hasAlifeObject = obj != nullptr;
                            E.painter_stamp=painter_event.painter_stamp;

							events_to_prefetch.push_back(E);

							if (spawn_antifreeze_debug) Msg("[ProcessGameEvents] added M_SPAWN to prefetch_events: section %s, obj_id %d, parent_id %d, event_id %d", section.c_str(), obj_id, parent_id, dest);
							it++; // Move to next event
							continue;
						}
					}					

					// A child spawned before its postponed parent would drop to the ground where the parent stands
					if (parent_id != 0xffff && !Objects.net_Find(parent_id))
					{
						auto& E = data->E;
						E.p = P;
						E.id = obj_id;
						E.hasAlifeObject = ai().alife().objects().object(obj_id, true) != nullptr;
						E.painter_stamp=painter_event.painter_stamp;

						events_to_prefetch.push_back(E);
						it++; // Move to next event
						continue;
					}
				}
			}
#endif
//-AVO
			it++; // Move to next event
			switch (ID)
			{
			case M_SPAWN:
				{
					PROF_EVENT("ProcessGameEvents M_SPAWN", PROF_CAT(GameLogic));

#ifdef SPAWN_ANTIFREEZE
					if (spawn_antifreeze_debug)
					{
						u16 parent_id;
						shared_str section;
						u16 obj_id = GetSpawnInfo(P, parent_id, section);
						Msg("[ProcessGameEvents] M_SPAWN: section %s, obj_id %d, parent_id %d, event_id %d", section.c_str(), obj_id, parent_id, dest);
					}
#endif

                    if(m_painter_spawn_stream){
                        const auto admission=m_painter_spawn_stream->Admit(painter_event,true);
                        if(admission==painter_stream::Admission::Held)break;
                        if(admission==painter_stream::Admission::Retry){xrSRWLockGuard guard(prefetch_lock);game_events->queue.push_back(std::move(painter_event));break;}
                    }
					u16 dummy16;
					P.r_begin(dummy16);
					cl_Process_Spawn(P);
                    if(m_painter_spawn_stream)m_painter_spawn_stream->SpawnApplied(painter_event);
					break;
				}
			case M_EVENT:
				{
					PROF_EVENT("ProcessGameEvents M_EVENT", PROF_CAT(GameLogic));
					cl_Process_Event(dest, type, P);
					break;
				}
			case M_MOVE_PLAYERS:
				{
					PROF_EVENT("ProcessGameEvents M_MOVE_PLAYERS", PROF_CAT(GameLogic));
					u8 Count = P.r_u8();
					for (u8 i = 0; i < Count; i++)
					{
						u16 ID = P.r_u16();
						Fvector NewPos, NewDir;
						P.r_vec3(NewPos);
						P.r_vec3(NewDir);
						CActor* OActor = smart_cast<CActor*>(Objects.net_Find(ID));
						if (0 == OActor)
							break;
						OActor->MoveActor(NewPos, NewDir);
					}
					auto& PRespond = data->PRespond;
					PRespond.w_begin(M_MOVE_PLAYERS_RESPOND);
					Send(PRespond, net_flags(TRUE, TRUE));
					break;
				}
			case M_STATISTIC_UPDATE:
				{
					PROF_EVENT("ProcessGameEvents M_STATISTIC_UPDATE", PROF_CAT(GameLogic));
					if (GameID() != eGameIDSingle)
						Game().m_WeaponUsageStatistic->OnUpdateRequest(&P);
					break;
				}
			case M_FILE_TRANSFER:
				{
					PROF_EVENT("ProcessGameEvents M_FILE_TRANSFER", PROF_CAT(GameLogic));
					if (m_file_transfer) // in case of net_Stop
						m_file_transfer->on_message(&P);
					break;
				}
			case M_GAMEMESSAGE:
				{
					PROF_EVENT("ProcessGameEvents M_GAMEMESSAGE", PROF_CAT(GameLogic));
					Game().OnGameMessage(P);
					break;
				}
			default:
				{
					VERIFY(0);
					break;
				}
			}
		}
	}

#ifdef SPAWN_ANTIFREEZE
	if (!events_to_prefetch.empty())
	{
		xrSRWLockGuard g(prefetch_lock);
		prefetch_events->insert(prefetch_events->end(), events_to_prefetch.begin(), events_to_prefetch.end());
		unpausePrefetchThreadSignal();
	}
	if (!events_to_postpone.empty())
	{
		xrSRWLockGuard g(prefetch_lock);
		auto& queue = game_events->queue;
		queue.insert(queue.begin(), std::make_move_iterator(events_to_postpone.begin()), std::make_move_iterator(events_to_postpone.end()));
	}
#endif

	if (OnServer() && GameID() != eGameIDSingle)
		Game().m_WeaponUsageStatistic->Send_Check_Respond();
}

#ifdef DEBUG_MEMORY_MANAGER
extern Flags32 psAI_Flags;
extern float debug_on_frame_gather_stats_frequency;

struct debug_memory_guard
{
    inline debug_memory_guard()
    {
        mem_alloc_gather_stats(!!psAI_Flags.test(aiDebugOnFrameAllocs));
        mem_alloc_gather_stats_frequency(debug_on_frame_gather_stats_frequency);
    }
};
#endif

void CLevel::MakeReconnect()
{
	if (!Engine.Event.Peek("KERNEL:disconnect"))
	{
		Engine.Event.Defer("KERNEL:disconnect");
		char const* server_options = nullptr;
		char const* client_options = nullptr;
		if (m_caServerOptions.c_str())
		{
			server_options = xr_strdup(*m_caServerOptions);
		}
		else
		{
			server_options = xr_strdup("");
		}
		if (m_caClientOptions.c_str())
		{
			client_options = xr_strdup(*m_caClientOptions);
		}
		else
		{
			client_options = xr_strdup("");
		}
		Engine.Event.Defer("KERNEL:start", size_t(server_options), size_t(client_options));
	}
}

void CLevel::SkipMusicTrack()
{
	if (m_level_sound_manager)
		m_level_sound_manager->SkipMusicTrack();
}

BOOL mt_ph_commander = FALSE;
BOOL mt_TaskManager = FALSE;
void PainterSpawnFrameFlush(u32 current_frame); // Level_network_spawn.cpp (R11 spawn attribution)

#include "PainterFlightTiming.h"
#include "../Layers/xrRender/PainterHitMain.h"
#include "PainterBurnHost_impl.h"

#if XRCORE_PROFILER == PROFILER_OPTICK
extern std::atomic<u32> g_prof_stalker_updates;
extern std::atomic<u32> g_prof_binder_updates;
#endif
void CLevel::OnFrame()
{
	PROF_EVENT("CLevel::OnFrame()", PROF_CAT(GameLogic));
    PERF_SCOPE("main_level_frame", "CLevel::OnFrame", Device.dwFrame);
	{
		static u32 goyu_memdiag_next = 0;
		if (!Device.dwPrecacheFrame && Device.dwTimeGlobal >= goyu_memdiag_next)
		{
			const bool first = goyu_memdiag_next == 0 || Device.dwTimeGlobal - goyu_memdiag_next > 60000;
			goyu_memdiag_next = Device.dwTimeGlobal + 30000;
			GoyuMemDiag(first ? "in_game_first" : "in_game");
		}
	}
	PainterSpawnFrameFlush(Device.dwFrame);
	painter_hit_main::flush_volley(Device.dwFrame);
    painter_flight_perf::flush(Device.dwFrame);
    painter_burn_host::frame();

    // demonized: update wallmarks before rendering
    ::Render->update_Wallmarks();

#ifdef DEBUG_MEMORY_MANAGER
    debug_memory_guard __guard__;
#endif
#ifdef DEBUG
    DBG_RenderUpdate();
#endif
	Fvector temp_vector;
	m_feel_deny.feel_touch_update(temp_vector, 0.f);
	if (GameID() != eGameIDSingle)
		psDeviceFlags.set(rsDisableObjectsAsCrows, true);
	else
		psDeviceFlags.set(rsDisableObjectsAsCrows, false);
	// commit events from bullet manager from prev-frame
	Device.Statistic->TEST0.Begin();
	BulletManager().CommitEvents();
	Device.Statistic->TEST0.End();
	// Client receive
	if (net_isDisconnected())
	{
		if (OnClient() && GameID() != eGameIDSingle)
		{
#ifdef DEBUG
            Msg("--- I'm disconnected, so clear all objects...");
#endif
			ClearAllObjects();
		}
		Engine.Event.Defer("kernel:disconnect");
		return;
	}
	else
	{
		Device.Statistic->netClient1.Begin();
		{
			PERF_SCOPE("load_tail_level", "client receive", Device.dwFrame);
			ClientReceive();
		}
		Device.Statistic->netClient1.End();
	}
	
	{
		PERF_SCOPE("load_tail_level", "game events", Device.dwFrame);
		ProcessGameEvents();
	}
#ifdef SPAWN_ANTIFREEZE
	{
		bool queueEmpty = false;
		{
			xrSRWLockGuard g(prefetch_lock);
			queueEmpty = spawn_events->queue.empty();
		}
		if (queueEmpty)
			deferred_spawn_ids.clear(); // deferred spawns live in the queue; none left, nothing to wait for
		else
		{
			{
				PERF_SCOPE("load_tail_level", "sort spawn queue", Device.dwFrame);
				SortSpawnEventsQueue();
			}
			{
				PERF_SCOPE("load_tail_level", "spawn events", Device.dwFrame);
				ProcessSpawnEvents();
			}
		}
	}
#endif

	if(m_painter_spawn_stream)m_painter_spawn_stream->Advance();
	if (m_bNeed_CrPr)
		make_NetCorrectionPrediction();
	if (!g_dedicated_server)
	{
		// the map update may run on the parallel thread so removals are reported to script from here
		{
			PERF_SCOPE("load_tail_level", "map removal callbacks", Device.dwFrame);
			MapManager().FlushRemovedNotify();
		}

		if (g_mt_config.test(mtMap))
			Device.seqParallel.push_back(xr_make_delegate(m_map_manager, &CMapManager::Update));
		else
		{
			PERF_SCOPE("load_tail_level", "map manager update", Device.dwFrame);
			MapManager().Update();
		}

        if (!mt_TaskManager && Device.dwPrecacheFrame == 0)
            GameTaskManager().UpdateTasks();
	}

    painter_gut_spill::update_live();
	// Inherited update
	{
		PERF_SCOPE("load_tail_level", "level object update", Device.dwFrame);
		inherited::OnFrame();
	}
#if XRCORE_PROFILER == PROFILER_OPTICK
	PROF_TAG("stalker UpdateCL", g_prof_stalker_updates.exchange(0));
	PROF_TAG("binder updates", g_prof_binder_updates.exchange(0));
#endif
	// Draw client/server stats
	if (!g_dedicated_server && psDeviceFlags.test(rsStatistic))
	{
		CGameFont* F = UI().Font().pFontDI;
		if (!psNET_direct_connect)
		{
			if (IsServer())
			{
				const IServerStatistic* S = Server->GetStatistic();
				F->SetHeightI(0.015f);
				F->OutSetI(0.0f, 0.5f);
				F->SetColor(D3DCOLOR_XRGB(0, 255, 0));
				F->OutNext("IN:  %4d/%4d (%2.1f%%)", S->bytes_in_real, S->bytes_in,
				           100.f * float(S->bytes_in_real) / float(S->bytes_in));
				F->OutNext("OUT: %4d/%4d (%2.1f%%)", S->bytes_out_real, S->bytes_out,
				           100.f * float(S->bytes_out_real) / float(S->bytes_out));
				F->OutNext("client_2_sever ping: %d", net_Statistic.getPing());
				F->OutNext("SPS/Sended : %4d/%4d", S->dwBytesPerSec, S->dwBytesSended);
				F->OutNext("sv_urate/cl_urate : %4d/%4d", psNET_ServerUpdate, psNET_ClientUpdate);
				F->SetColor(D3DCOLOR_XRGB(255, 255, 255));
				struct net_stats_functor
				{
					xrServer* m_server;
					CGameFont* F;

					void operator()(IClient* C)
					{
						m_server->UpdateClientStatistic(C);
						F->OutNext("0x%08x: P(%d), BPS(%2.1fK), MRR(%2d), MSR(%2d), Retried(%2d), Blocked(%2d)",
						           //Server->game->get_option_s(*C->Name,"name",*C->Name),
						           C->ID.value(),
						           C->stats.getPing(),
						           float(C->stats.getBPS()), // /1024,
						           C->stats.getMPS_Receive(),
						           C->stats.getMPS_Send(),
						           C->stats.getRetriedCount(),
						           C->stats.dwTimesBlocked);
					}
				};
				net_stats_functor tmp_functor;
				tmp_functor.m_server = Server;
				tmp_functor.F = F;
				Server->ForEachClientDo(tmp_functor);
			}
			if (IsClient())
			{
				IPureClient::UpdateStatistic();
				F->SetHeightI(0.015f);
				F->OutSetI(0.0f, 0.5f);
				F->SetColor(D3DCOLOR_XRGB(0, 255, 0));
				F->OutNext("client_2_sever ping: %d", net_Statistic.getPing());
				F->OutNext("sv_urate/cl_urate : %4d/%4d", psNET_ServerUpdate, psNET_ClientUpdate);
				F->SetColor(D3DCOLOR_XRGB(255, 255, 255));
				F->OutNext("BReceivedPs(%2d), BSendedPs(%2d), Retried(%2d), Blocked(%2d)",
				           net_Statistic.getReceivedPerSec(),
				           net_Statistic.getSendedPerSec(),
				           net_Statistic.getRetriedCount(),
				           net_Statistic.dwTimesBlocked);
#ifdef DEBUG
                if (!pStatGraphR)
                {
                    pStatGraphR = xr_new<CStatGraph>();
                    pStatGraphR->SetRect(50, 700, 300, 68, 0xff000000, 0xff000000);
                    //m_stat_graph->SetGrid(0, 0.0f, 10, 1.0f, 0xff808080, 0xffffffff);
                    pStatGraphR->SetMinMax(0.0f, 65536.0f, 1000);
                    pStatGraphR->SetStyle(CStatGraph::stBarLine);
                    pStatGraphR->AppendSubGraph(CStatGraph::stBarLine);
                }
                pStatGraphR->AppendItem(float(net_Statistic.getBPS()), 0xff00ff00, 0);
                F->OutSet(20.f, 700.f);
                F->OutNext("64 KBS");
#endif
			}
		}
	}
	else
	{
#ifdef DEBUG
        if (pStatGraphR)
            xr_delete(pStatGraphR);
#endif
	}
#ifdef DEBUG
    g_pGamePersistent->Environment().m_paused = m_bEnvPaused;
#endif
	g_pGamePersistent->Environment().SetGameTime(GetEnvironmentGameDayTimeSec(),
	                                             game->GetEnvironmentGameTimeFactor());
	// Never run Lua script processors or physics commanders on Device.seqParallel when mtLUA_GC is enabled.
	const bool defer_ph_commander = mt_ph_commander && !g_mt_config.test(mtLUA_GC);
	if (!defer_ph_commander)
	{
		PROF_EVENT("m_ph_commander", PROF_CAT(Script));
        {
            BloodNativeProfile::Scope profileScript(BloodNativeProfile::Stage::ScriptLevelUpdate);
		    if (CScriptProcess* sp = ai().script_engine().script_process(ScriptEngine::eScriptProcessorLevel))
			    sp->update();
        }

		{
			PROF_EVENT("ph_commander", PROF_CAT(Physics));
			m_ph_commander->update();
		}
		{
			PROF_EVENT("ph_commander_scripts", PROF_CAT(Script));
			m_ph_commander_scripts->update();
		}
	}

	// update static sounds
	if (!g_dedicated_server)
	{
		if (g_mt_config.test(mtLevelSounds))
		{
			Device.seqParallel.push_back(xr_make_delegate(
				m_level_sound_manager, &CLevelSoundManager::Update));
		}
		else
			m_level_sound_manager->Update();
	}

	// defer LUA-GC-STEP
	if (!g_dedicated_server)
	{
		if (g_mt_config.test(mtLUA_GC))
			Device.seqParallel.push_back(xr_make_delegate(this, &CLevel::script_gc));
		else
			script_gc();
	}
	if (pStatGraphR)
	{
		static float fRPC_Mult = 10.0f;
		static float fRPS_Mult = 1.0f;
		pStatGraphR->AppendItem(float(m_dwRPC) * fRPC_Mult, 0xffff0000, 1);
		pStatGraphR->AppendItem(float(m_dwRPS) * fRPS_Mult, 0xff00ff00, 0);
	}

	for (auto& pair : m_script_attachments)
    {
		pair.second->Update();
        pair.second->UpdateXFORM(nullptr, nullptr);
    }
	script_attachment::RunMotionEndCallbacks();

	for (auto& light : g_pGamePersistent->ScriptLights)
		light->Update();

	for (auto& glow : g_pGamePersistent->ScriptGlows)
		glow->Update();
}

int psLUA_GCSTEP = 300;
int psLua_ParallelGCStep = 75;
extern BOOL psLua_ParallelGC;
extern BOOL psLua_ParallelGC_debug;

void CLevel::script_gc()
{
	PROF_TAG("lua KB", lua_gc(ai().script_engine().lua(), LUA_GCCOUNT, 0));
	if (mt_ph_commander && !g_mt_config.test(mtLUA_GC))
	{
		PROF_EVENT("m_ph_commander", PROF_CAT(Script));
		{
			PERF_SCOPE("script_process", "CLevel::script_gc");
			BloodNativeProfile::Scope profileScript(BloodNativeProfile::Stage::ScriptLevelUpdate);
			if (CScriptProcess* sp = ai().script_engine().script_process(ScriptEngine::eScriptProcessorLevel))
				sp->update();
		}

		{
			PROF_EVENT("ph_commander", PROF_CAT(Physics));
			PERF_SCOPE("physics_commander", "CLevel::script_gc");
			m_ph_commander->update();
		}
		{
			PROF_EVENT("ph_commander_scripts", PROF_CAT(Script));
			PERF_SCOPE("physics_script_commander", "CLevel::script_gc");
			m_ph_commander_scripts->update();
		}
	}
	if (!(psLua_ParallelGC && Device.LuaGC))
	{
		PROF_EVENT("CLevel::script_gc", PROF_CAT(Script));
		{
			PERF_SCOPE("lua_gc_step", "CLevel::script_gc");
			lua_gc(ai().script_engine().lua(), LUA_GCSTEP, psLUA_GCSTEP);
		}
	}
	
}

// demonized: bind LuaGC call to be available in device.cpp
bool CLevel::Load(u32 dwNum)
{
    PROF_EVENT("CLevel::Load", PROF_CAT(Scene));
    inherited::Load(dwNum);
    Msg("Device.LuaGC bind");
    Device.LuaGC.bind(&CLevel::LuaGC);
    Device.LuaGCDebug.bind(&CLevel::LuaGCDebug);
    return true;
}

// demonized: called from Device, via Device.LuaGC pointer
int CLevel::LuaGC()
{
    return lua_gc(ai().script_engine().lua(), LUA_GCSTEP, psLua_ParallelGCStep);
}
void CLevel::LuaGCDebug()
{
    static int mem_kb = 0;
    mem_kb = lua_gc(ai().script_engine().lua(), LUA_GCCOUNT, 0);
    Msg("[Lua] CLevel::LuaGCDebug mem_kb %llu, times performed %d", mem_kb, Device.LuaGCCount);
}

#ifdef DEBUG_PRECISE_PATH
void test_precise_path();
#endif

#ifdef DEBUG
extern Flags32 dbg_net_Draw_Flags;
#endif

extern void draw_wnds_rects();
extern bool use_reshade;
extern void render_reshade_effects();

extern int ps_r4_hdr10_pda; // NOTE: this is a hack to avoid double HDR tonemapping the PDA

void CLevel::OnRender()
{
	Device.dwViewport++; // pip advance the per-viewport cache key once per frame (keeps non-R4 invalidating)
	// PDA
	if (game && CurrentGameUI() && &CurrentGameUI()->GetPdaMenu() != nullptr)
	{
		CUIPdaWnd* pda = &CurrentGameUI()->GetPdaMenu();
		if (psActorFlags.test(AF_3D_PDA) && pda->IsShown())
		{
			RENDER_SCOPE(ui_pda_3d);
			ps_r4_hdr10_pda = 1; // !!! HACK !!!

			pda->Draw();
			CUICursor* cursor = &UI().GetUICursor();

			if (cursor)
			{
				static bool need_reset;
				bool is_top = CurrentGameUI()->TopInputReceiver() == pda;

				if (pda->IsEnabled() && is_top && !Console->bVisible)
				{
					if (need_reset)
					{
						need_reset = false;
						pda->ResetCursor();
					}

					Frect &pda_border = pda->m_cursor_box;
					Fvector2 cursor_pos = cursor->GetCursorPosition();

					if (!pda_border.in(cursor_pos))
					{
						clamp(cursor_pos.x, pda_border.left, pda_border.right);
						clamp(cursor_pos.y, pda_border.top, pda_border.bottom);
						cursor->SetUICursorPosition(cursor_pos);
					}

					Fvector2 cursor_pos_dif;
					cursor_pos_dif.set(cursor_pos);
					cursor_pos_dif.sub(pda->last_cursor_pos);
					pda->last_cursor_pos.set(cursor_pos);
					pda->MouseMovement(cursor_pos_dif.x, cursor_pos_dif.y);
				}
				else
					need_reset = true;

				if (is_top)
					cursor->OnRender();
			}
			Render->RenderToTarget(Render->rtPDA);

			ps_r4_hdr10_pda = 0;
		}

		if (Actor() && Actor()->m_bDelayDrawPickupItems)
		{
			Actor()->m_bDelayDrawPickupItems = false;
			Actor()->DrawPickupItems();
		}
	}

	inherited::OnRender();
	if (!game)
		return;
	Game().OnRender();
	{
		RENDER_SCOPE(ui_tracers);
		BulletManager().Render();
	}

	if (!Device.true_pip_on && Device.m_SecondViewport.IsSVPFrame())
		Render->RenderToTarget(Render->rtSVP);

	if (use_reshade)
	{
		RENDER_SCOPE(reshade);
		render_reshade_effects();
	}

	{
		RENDER_SCOPE(ui_hud);
		HUD().RenderUI();
	}

	{
		RENDER_SCOPE(script_debug);
		ScriptDebugRender();
	}

	// both draws do nothing unless one of these flags is set; skip the per-object casts otherwise
	if (psDeviceFlags2.test(rsDBGDrawPHShapes | rsDBGDrawPHBones))
	{
		for (u32 I = 0; I < Level().Objects.o_count(); I++)
		{
			CObject* _O = Level().Objects.o_get_by_iterator(I);
			CGameObject* obj = smart_cast<CGameObject*>(_O);
			if (obj) obj->DBGDrawPhysicsShell();
		}

		for (auto& pair : m_script_attachments)
			pair.second->DBGDrawPhysicsShell();
	}

#ifdef DEBUG
    draw_wnds_rects();
    physics_world()->OnRender();
#endif
#ifdef DEBUG
    if (ai().get_level_graph())
        ai().level_graph().render();
#ifdef DEBUG_PRECISE_PATH
    test_precise_path();
#endif
    CAI_Stalker* stalker = smart_cast<CAI_Stalker*>(Level().CurrentEntity());
    if (stalker)
        stalker->OnRender();
    if (bDebug)
    {
        for (u32 I = 0; I < Level().Objects.o_count(); I++)
        {
            CObject* _O = Level().Objects.o_get_by_iterator(I);
            CAI_Stalker* stalker = smart_cast<CAI_Stalker*>(_O);
            if (stalker)
                stalker->OnRender();
            CCustomMonster* monster = smart_cast<CCustomMonster*>(_O);
            if (monster)
                monster->OnRender();
            CPhysicObject* physic_object = smart_cast<CPhysicObject*>(_O);
            if (physic_object)
                physic_object->OnRender();
            CSpaceRestrictor* space_restrictor = smart_cast<CSpaceRestrictor*>(_O);
            if (space_restrictor)
                space_restrictor->OnRender();
            CClimableObject* climable = smart_cast<CClimableObject*>(_O);
            if (climable)
                climable->OnRender();
            CTeamBaseZone* team_base_zone = smart_cast<CTeamBaseZone*>(_O);
            if (team_base_zone)
                team_base_zone->OnRender();
            if (GameID() != eGameIDSingle)
            {
                CInventoryItem* pIItem = smart_cast<CInventoryItem*>(_O);
                if (pIItem)
                    pIItem->OnRender();
            }
            if (dbg_net_Draw_Flags.test(dbg_draw_skeleton)) //draw skeleton
            {
                CGameObject* pGO = smart_cast<CGameObject*>	(_O);
                if (pGO && pGO != Level().CurrentViewEntity() && !pGO->H_Parent())
                {
                    if (pGO->Position().distance_to_sqr(Device.vCameraPosition) < 400.0f)
                    {
                        pGO->dbg_DrawSkeleton();
                    }
                }
            }
        }
        //  [7/5/2005]
        if (Server && Server->game) Server->game->OnRender();
        //  [7/5/2005]
        ObjectSpace.dbgRender();
        UI().Font().pFontStat->OutSet(170, 630);
        UI().Font().pFontStat->SetHeight(16.0f);
        UI().Font().pFontStat->SetColor(0xffff0000);
        if (Server)
            UI().Font().pFontStat->OutNext("Client Objects:      [%d]", Server->GetEntitiesNum());
        UI().Font().pFontStat->OutNext("Server Objects:      [%d]", Objects.o_count());
        UI().Font().pFontStat->OutNext("Interpolation Steps: [%d]", Level().GetInterpolationSteps());
        if (Server)
        {
            UI().Font().pFontStat->OutNext("Server updates size: [%d]", Server->GetLastUpdatesSize());
        }
        UI().Font().pFontStat->SetHeight(8.0f);
    }
#endif
	debug_renderer().render();
#ifdef DEBUG
    if (bDebug)
    {
        DBG().draw_object_info();
        DBG().draw_text();
        DBG().draw_level_info();
    }
    DBG().draw_debug_text();
    if (psAI_Flags.is(aiVision))
    {
        for (u32 I = 0; I < Level().Objects.o_count(); I++)
        {
            CObject* object = Objects.o_get_by_iterator(I);
            CAI_Stalker* stalker = smart_cast<CAI_Stalker*>(object);
            if (!stalker)
                continue;
            stalker->dbg_draw_vision();
        }
    }

    if (psAI_Flags.test(aiDrawVisibilityRays))
    {
        for (u32 I = 0; I < Level().Objects.o_count(); I++)
        {
            CObject* object = Objects.o_get_by_iterator(I);
            CAI_Stalker* stalker = smart_cast<CAI_Stalker*>(object);
            if (!stalker)
                continue;
            stalker->dbg_draw_visibility_rays();
        }
    }
#endif
}

void CLevel::ScriptDebugRender()
{
	if (!m_debug_render_queue.size() && !m_debug_render_queue_immediate.size())
		return;

	bool hasVisibleObj = false;
	auto it = m_debug_render_queue.begin();
	auto it_e = m_debug_render_queue.end();
	for (; it != it_e; ++it)
	{
		DBG_ScriptObject* obj = (*it).second;
		if (obj->m_visible) {
			hasVisibleObj = true;
			obj->Render();
		}
	}

	if (m_debug_render_queue_immediate.size())
    {
        hasVisibleObj = true;

        for (auto& obj : m_debug_render_queue_immediate)
        {
            obj->Render();
            xr_delete(obj);
        }

        m_debug_render_queue_immediate.clear_and_free();
	}

	// demonized: fix of showing console window when there are no visible gizmos 
	if (hasVisibleObj)
		DRender->OnFrameEnd();
}

script_attachment* CLevel::add_attachment(LPCSTR name, script_attachment* att)
{
	R_ASSERT(att);
	remove_child(name, true);
	m_script_attachments.emplace(mk_pair(name, att));
	return att;
}

script_attachment* CLevel::get_attachment(LPCSTR name)
{
	if (m_script_attachments.size())
	{
		auto& att = m_script_attachments.find(name);
		if (att != m_script_attachments.end())
			return att->second;
	}

	return nullptr;
}

void CLevel::remove_child(LPCSTR name, bool destroy)
{
	script_attachment* attachment = get_attachment(name);
	if (!attachment)
		return;

	if (destroy)
		xr_delete(attachment);

	m_script_attachments.erase(name);
}

void CLevel::remove_attachment(script_attachment* child)
{
	if (!child) return;
	if (m_script_attachments.size())
	{
		script_attachment* attachment = get_attachment(child->GetName());
		if (!attachment || attachment != child)
			return;

		remove_child(child->GetName(), true);
	}
}

void CLevel::iterate_attachments(::luabind::functor<bool> functor)
{
	if (!m_script_attachments.size())
		return;

	for (auto& pair : m_script_attachments)
		if (functor(pair.first.c_str(), pair.second) == true)
			return;
}

void CLevel::OnEvent(EVENT E, u64 P1, u64 /**P2/**/)
{
	if (E == eEntitySpawn)
	{
		char Name[128];
		Name[0] = 0;
		sscanf(LPCSTR(P1), "%s", Name);
		Level().g_cl_Spawn(Name, 0xff, M_SPAWN_OBJECT_LOCAL, Fvector().set(0, 0, 0));
	}
	else if (E == eChangeRP && P1)
	{
	}
	else if (E == eDemoPlay && P1)
	{
		char* name = (char*)P1;
		string_path RealName;
		xr_strcpy(RealName, name);
		xr_strcat(RealName, ".xrdemo");
		Cameras().AddCamEffector(xr_new<CDemoPlay>(RealName, 1.3f, 0));
	}
	else if (E == eChangeTrack && P1)
	{
		// int id = atoi((char*)P1);
		// Environment->Music_Play(id);
	}
	else if (E == eEnvironment)
	{
		// int id=0; float s=1;
		// sscanf((char*)P1,"%d,%f",&id,&s);
		// Environment->set_EnvMode(id,s);
	}
}

void CLevel::AddObject_To_Objects4CrPr(CGameObject* pObj)
{
	if (!pObj)
		return;
	for (CGameObject* obj : pObjects4CrPr)
	{
		if (obj == pObj)
			return;
	}
	pObjects4CrPr.push_back(pObj);
}

void CLevel::AddActor_To_Actors4CrPr(CGameObject* pActor)
{
	if (!pActor)
		return;
	if (!smart_cast<CActor*>(pActor)) return;
	for (CGameObject* act : pActors4CrPr)
	{
		if (act == pActor)
			return;
	}
	pActors4CrPr.push_back(pActor);
}

void CLevel::RemoveObject_From_4CrPr(CGameObject* pObj)
{
	if (!pObj)
		return;
	auto objIt = std::find(pObjects4CrPr.begin(), pObjects4CrPr.end(), pObj);
	if (objIt != pObjects4CrPr.end())
	{
		pObjects4CrPr.erase(objIt);
	}
	auto aIt = std::find(pActors4CrPr.begin(), pActors4CrPr.end(), pObj);
	if (aIt != pActors4CrPr.end())
	{
		pActors4CrPr.erase(aIt);
	}
}

void CLevel::make_NetCorrectionPrediction()
{
	m_bNeed_CrPr = false;
	m_bIn_CrPr = true;
	u64 NumPhSteps = physics_world()->StepsNum();
	physics_world()->StepsNum() -= m_dwNumSteps;
	if (ph_console::g_bDebugDumpPhysicsStep && m_dwNumSteps > 10)
	{
		Msg("!!!TOO MANY PHYSICS STEPS FOR CORRECTION PREDICTION = %d !!!", m_dwNumSteps);
		m_dwNumSteps = 10;
	}
	physics_world()->Freeze();
	//setting UpdateData and determining number of PH steps from last received update
	for (CGameObject* obj : pObjects4CrPr)
	{
		if (!obj)
			continue;
		obj->PH_B_CrPr();
	}
	//first prediction from "delivered" to "real current" position
	//making enought PH steps to calculate current objects position based on their updated state
	for (u32 i = 0; i < m_dwNumSteps; i++)
	{
		physics_world()->Step();

		for (CGameObject* act : pActors4CrPr)
		{
			if (!act || act->CrPr_IsActivated())
				continue;
			act->PH_B_CrPr();
		}
	}
	for (CGameObject* obj : pObjects4CrPr)
	{
		if (!obj)
			continue;
		obj->PH_I_CrPr();
	}
	if (!InterpolationDisabled())
	{
		for (u32 i = 0; i < lvInterpSteps; i++) //second prediction "real current" to "future" position
		{
			physics_world()->Step();
		}
		for (CGameObject* obj : pObjects4CrPr)
		{
			if (!obj)
				continue;
			obj->PH_A_CrPr();
		}
	}
	physics_world()->UnFreeze();
	physics_world()->StepsNum() = NumPhSteps;
	m_dwNumSteps = 0;
	m_bIn_CrPr = false;
	pObjects4CrPr.clear();
	pActors4CrPr.clear();
}

u32 CLevel::GetInterpolationSteps()
{
	return lvInterpSteps;
}

void CLevel::UpdateDeltaUpd(u32 LastTime)
{
	u32 CurrentDelta = LastTime - m_dwLastNetUpdateTime;
	if (CurrentDelta < m_dwDeltaUpdate)
		CurrentDelta = iFloor(float(m_dwDeltaUpdate * 10 + CurrentDelta) / 11);
	m_dwLastNetUpdateTime = LastTime;
	m_dwDeltaUpdate = CurrentDelta;
	if (0 == g_cl_lvInterp)
		ReculcInterpolationSteps();
	else if (g_cl_lvInterp > 0)
	{
		lvInterpSteps = iCeil(g_cl_lvInterp / fixed_step);
	}
}

void CLevel::ReculcInterpolationSteps()
{
	lvInterpSteps = iFloor(float(m_dwDeltaUpdate) / (fixed_step * 1000));
	if (lvInterpSteps > 60)
		lvInterpSteps = 60;
	if (lvInterpSteps < 3)
		lvInterpSteps = 3;
}

bool CLevel::InterpolationDisabled()
{
	return g_cl_lvInterp < 0;
}

void CLevel::SetNumCrSteps(u32 NumSteps)
{
	m_bNeed_CrPr = true;
	if (m_dwNumSteps > NumSteps)
		return;
	m_dwNumSteps = NumSteps;
	if (m_dwNumSteps > 1000000)
	{
		VERIFY(0);
	}
}

ALife::_TIME_ID CLevel::GetStartGameTime()
{
	return (game->GetStartGameTime());
}

ALife::_TIME_ID CLevel::GetGameTime()
{
	return (game->GetGameTime());
}

ALife::_TIME_ID CLevel::GetEnvironmentGameTime()
{
	return (game->GetEnvironmentGameTime());
}

u8 CLevel::GetDayTime()
{
	u32 dummy32, hours;
	GetGameDateTime(dummy32, dummy32, dummy32, hours, dummy32, dummy32, dummy32);
	VERIFY(hours < 256);
	return u8(hours);
}

float CLevel::GetGameDayTimeSec()
{
	return (float(s64(GetGameTime() % (24 * 60 * 60 * 1000))) / 1000.f);
}

u32 CLevel::GetGameDayTimeMS()
{
	return (u32(s64(GetGameTime() % (24 * 60 * 60 * 1000))));
}

float CLevel::GetEnvironmentGameDayTimeSec()
{
	return (float(s64(GetEnvironmentGameTime() % (24 * 60 * 60 * 1000))) / 1000.f);
}

void CLevel::GetGameDateTime(u32& year, u32& month, u32& day, u32& hours, u32& mins, u32& secs, u32& milisecs)
{
	split_time(GetGameTime(), year, month, day, hours, mins, secs, milisecs);
}

float CLevel::GetGameTimeFactor()
{
	return (game ? game->GetGameTimeFactor() : 1.0f);
}

void CLevel::SetGameTimeFactor(const float fTimeFactor)
{
	game->SetGameTimeFactor(fTimeFactor);
}

void CLevel::SetGameTimeFactor(ALife::_TIME_ID GameTime, const float fTimeFactor)
{
	game->SetGameTimeFactor(GameTime, fTimeFactor);
}

void CLevel::SetEnvironmentGameTimeFactor(u64 const& GameTime, float const& fTimeFactor)
{
	if (!game)
		return;
	game->SetEnvironmentGameTimeFactor(GameTime, fTimeFactor);
}

bool CLevel::IsServer()
{
	if (!Server || IsDemoPlayStarted())
		return false;
	return true;
}

bool CLevel::IsClient()
{
	if (IsDemoPlayStarted())
		return true;
	if (Server)
		return false;
	return true;
}

void CLevel::OnAlifeSimulatorUnLoaded()
{
	MapManager().ResetStorage();
	GameTaskManager().ResetStorage();
	delete_data(m_debug_render_queue);
	delete_data(m_debug_render_queue_immediate);
}

void CLevel::OnAlifeSimulatorLoaded()
{
	MapManager().ResetStorage();
	GameTaskManager().ResetStorage();
	delete_data(m_debug_render_queue);
	delete_data(m_debug_render_queue_immediate);
}

void CLevel::OnSessionTerminate(LPCSTR reason)
{
	MainMenu()->OnSessionTerminate(reason);
}

u32 GameID()
{
	return Game().Type();
}

CZoneList* CLevel::create_hud_zones_list()
{
	hud_zones_list = xr_new<CZoneList>();
	hud_zones_list->clear();
	return hud_zones_list;
}

bool CZoneList::feel_touch_contact(CObject* O)
{
	TypesMapIt it = m_TypesMap.find(O->cNameSect());
	bool res = (it != m_TypesMap.end());
	CCustomZone* pZone = smart_cast<CCustomZone*>(O);
	if (pZone && !pZone->IsEnabled())
	{
		res = false;
	}
	return res;
}

CZoneList::CZoneList()
{
}

CZoneList::~CZoneList()
{
	clear();
	destroy();
}

void CLevel::PainterStopSpawnPrefetch()
{
#ifdef SPAWN_ANTIFREEZE
    if(!m_painter_prefetch_thread)return;
    closeSignal.store(true,std::memory_order_release);unpausePrefetchThreadSignal();
    R_ASSERT2(WaitForSingleObject(m_painter_prefetch_thread,INFINITE)==WAIT_OBJECT_0,"Spawn prefetch join failed");
    CloseHandle(m_painter_prefetch_thread);m_painter_prefetch_thread=nullptr;
#endif
}
void CLevel::PainterRetireSpawnStream(){if(m_painter_spawn_stream)m_painter_spawn_stream->WorldStopped();}
bool CLevel::PainterNativeBacklogBefore(const NET_Event& event)
{
    const auto& candidate=event.painter_stamp;if(!candidate.authenticated||!candidate.arrival)return false;
    auto same=[](const painter_stream::Birth& a,const painter_stream::Birth& b){return a.world==b.world&&a.activation==b.activation&&a.server_birth==b.server_birth&&a.id==b.id;};
    auto blocks=[&](const NET_Event& older){
        const auto& at=older.painter_stamp;
        if(!at.authenticated||!at.arrival||at.arrival>=candidate.arrival)return false;
        if(same(at.owner,candidate.owner))return true;
        for(unsigned d=0;d<candidate.dependency_count;++d)if(same(at.owner,candidate.dependencies[d]))return true;
        return false;
    };
    xrSRWLockGuard guard(prefetch_lock,true);
    for(const auto& older:game_events->queue)if(blocks(older))return true;
#ifdef SPAWN_ANTIFREEZE
    for(const auto& older:spawn_events->queue)if(blocks(older))return true;
#endif
    return false;
}
#include "painter_stream/NativeStream_impl.h"
