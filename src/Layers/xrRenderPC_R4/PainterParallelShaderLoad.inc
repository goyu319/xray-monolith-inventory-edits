// The thread-local exists only while the loading/render owner is resolving cold program keys.
// Other callers of the same compiler always retain normal resource creation and error handling.
#include "PainterCompileBatch.h"
#include "../xrRender/PainterMaterialWarmKeys.h"
namespace painter_compile_load {
static thread_local painter_compile_batch::Batch* active=nullptr;
using Emit=void(*)(const char*,const char*,int,int);
static HRESULT checkedCache(const void* p,size_t n) {
    if (!painter_compile_batch::dxbc(p,n)) return E_FAIL;
    ++active->cached;
    return S_OK;
}
static HRESULT miss(const char* path,const char* name,u32 crc,const void* src,UINT size,const D3D_SHADER_MACRO* defs,
                    const char* entry,const char* target,DWORD flags,bool generated) {
    if (!generated) { ++active->failedReads; return E_FAIL; }
    includer owned;
    return active->capture(path,name,crc,src,size,defs,entry,target,flags,owned)?S_OK:E_FAIL;
}
static void request(const char* stem,const char* stage,int skin,int sample) {
    if (!stem || !stage || !active) return;
    string_path relative,editPath;
    strconcat(sizeof(relative),relative,::Render->getShaderPath(),stem,".",stage);
    IReader* f=FS.r_open("$game_shaders$",relative);
    if (!f) { ++active->failedReads; Msg("! [painter_shader_load] missing %s",relative); return; }
    const void* source=f->pointer(); u32 bytes=f->length();
    const bool directCS=stage[0]=='c';
    if (!directCS) {
        strconcat(sizeof(editPath),editPath,"shaders\\",relative);
        painterSourceEdits(editPath,f->pointer(),f->length(),source,bytes);
    }
    // ResourceManager scans its edited zero-terminated root for legacy entry names. shader_compile
    // upgrades main to the actual HW profile using the same feature-level and current macro set.
    std::string root(static_cast<const char*>(source),bytes);
    FS.r_close(f);
    std::string resource(stem),target,entry="main";
    if (stage[0]=='v') {
        target=HW.Caps.geometry_major>=2?"vs_2_0":"vs_1_1";
        if (skin>=0) resource+="_"+std::to_string(skin);
        for (const char* p:{"vs_1_1","vs_2_0"}) {
            const auto e=std::string("main_")+p;
            if (root.find(e)!=std::string::npos) { target=p; entry=e; }
        }
    } else if (stage[0]=='p') {
        target="ps_2_0";
        if (sample>=0) resource+="_"+std::to_string(sample);
        for (const char* p:{"ps_1_1","ps_1_2","ps_1_3","ps_1_4","ps_2_0"}) {
            const auto e=std::string("main_")+p;
            if (root.find(e)!=std::string::npos) { target=p; entry=e; }
        }
    } else if (directCS) target="cs_5_0";
    else { ++active->failedReads; return; }
    Engine.External.SetSkinningMode(skin); ::Render->m_MSAASample=sample;
    void* unused=nullptr;
    ::Render->shader_compile(resource.c_str(),reinterpret_cast<const DWORD*>(root.data()),bytes,
        entry.c_str(),target.c_str(),D3D10_SHADER_PACK_MATRIX_ROW_MAJOR,skin,unused);
}
static bool publish(const painter_compile_batch::Job& j) {
    if (FAILED(j.status) || !j.code) return false;
    const void* data=j.code->GetBufferPointer();
    const size_t length=j.code->GetBufferSize();
    if(length>UINT_MAX-8u || !painter_compile_batch::dxbc(data,length))return false;
    const u32 bytes=static_cast<u32>(length),sum=crc32(data,bytes);
    // Every destination was captured from shader_compile's generated-cache path.
    // Refuse promotion anywhere else, even if a malformed job is introduced.
    string_path root;FS.update_path(root,"$app_data_root$","shaders_cache\\r4\\");
    const std::string target=j.path;
    char cacheRoot[MAX_PATH],destination[MAX_PATH];
    const DWORD rn=GetFullPathNameA(root,MAX_PATH,cacheRoot,nullptr);
    const DWORD dn=GetFullPathNameA(target.c_str(),MAX_PATH,destination,nullptr);
    if(!rn || rn>=MAX_PATH || !dn || dn>=MAX_PATH || dn<=rn ||
       _strnicmp(destination,cacheRoot,rn) || destination[dn-1]=='\\' || destination[dn-1]=='/') {
        Msg("! [painter_shader_cache] phase=write result=outside_cache name=%s path=%s",j.name.c_str(),target.c_str());
        return false;
    }
    static std::atomic<unsigned> serial{0};
    const std::string pending=target.substr(0,target.find_last_of("/\\")+1)+".pending."+std::to_string(GetCurrentProcessId())+"."+
        std::to_string(serial.fetch_add(1,std::memory_order_relaxed));
    if(pending.size()>=sizeof(string_path))return false;
    auto check=[&](const char* path) {
        IReader* r=FS.r_open(path);if(!r)return false;
        const bool ok=r->length()==8u+bytes && r->r_u32()==j.sourceCrc &&
            r->r_u32()==sum && crc32(r->pointer(),r->elapsed())==sum;
        FS.r_close(r);return ok;
    };
    IWriter* w=FS.w_open(pending.c_str());
    if(!w || !w->valid()) {
        if(w)FS.w_close(w);
        FS.file_delete(pending.c_str());
        Msg("! [painter_shader_cache] phase=write result=open_failed name=%s path=%s",j.name.c_str(),target.c_str());
        return false;
    }
    w->w_u32(j.sourceCrc);w->w_u32(sum);w->w(data,bytes);FS.w_close(w);
    const bool verified=check(pending.c_str());
    const bool moved=verified && FS.file_replace_atomic(pending.c_str(),target.c_str());
    const bool ok=moved && check(target.c_str());
    if(!moved)FS.file_delete(pending.c_str());
    Msg("[painter_shader_cache] phase=write result=%s route=%s name=%s path=%s source_crc=%08x payload_crc=%08x bytes=%u",
        ok?"saved":!verified?"pending_invalid":!moved?"replace_failed":"readback_failed",
        j.route,j.name.c_str(),target.c_str(),j.sourceCrc,sum,bytes);
    return ok;
}
}
extern void PainterVisitWarmStock(void(*emit)(const char*,const char*,int,int));

#include "PainterShaderMenu.inc"

void PainterParallelWarmShaders() {
    using namespace painter_startup;
    if(!HW.pDevice || g_dedicated_server || painter_compile_load::active)return;
    auto& s=state();const u64 start=CPU::QPC();
    if(s.started && s.profile!=currentProfile()){s.workers.cancel();clear(s);}
    s.workers.promote();
    const auto ranked=list();
    Batch batch;
    unsigned saved=0,adopted=0;
    auto save=[&](Job& j) {
        if(!j.published && painter_compile_load::publish(j)){j.published=true;++saved;}
    };
    auto harvest=[&] {
        for(auto& j:batch.jobs) {
            acceptLibraries(j);
            if(ordinary(j) && accept(batch,j)){++adopted;save(j);}
        }
    };
    bool cancelled=false;
    for(const auto& p:ranked) {
        if(!PainterShaderLoadContinue()){cancelled=true;break;}
        const size_t before=batch.jobs.size();
        capture(batch,p);
        for(size_t i=before;i<batch.jobs.size();++i){
            auto& j=batch.jobs[i];queueLibraries(j,p.cost);
            if(ordinary(j))s.workers.submit(input(batch,j),p.cost);
        }
    }
    const u64 resolved=CPU::QPC();
    const unsigned pendingBefore=s.workers.pending();
    // GOYU: never wait for ever on helper processes. With no progress for 30 s the rest is compiled here.
    unsigned lastPending=s.workers.pending();ULONGLONG lastChange=GetTickCount64();
    while(!cancelled) {
        harvest();
        const unsigned now=s.workers.pending();
        PainterShaderLoadProgress(s.workers.total()-now,s.workers.total());
        if(!PainterShaderLoadContinue()){cancelled=true;break;}
        if(s.workers.waitFor(100))break;
        if(now!=lastPending){lastPending=now;lastChange=GetTickCount64();}
        else if(GetTickCount64()-lastChange>30000){
            Msg("! [GOYU] Painter shader helpers made no progress for 30 s (%u left); compiling them here",now);
            harvest();
            s.workers.cancel();
            break;
        }
    }
    // Preserve every completed validated program before cancelling pending children.
    harvest();
    if(cancelled)while(publishOne())PainterShaderLoadContinue();
    const unsigned earlySaved=s.earlySaved;
    // Admitted blobs/libraries are owned by the batch. Release idle compiler
    // processes before native fallback so their memory/CPU budgets do not overlap.
    s.workers.discard();
    unsigned available=std::thread::hardware_concurrency();
    DWORD_PTR mask=0,system=0;
    if(GetProcessAffinityMask(GetCurrentProcess(),&mask,&system) && mask){
        available=0;while(mask){mask&=mask-1;++available;}
    }
    unsigned nativeThreads=0;
    if(!cancelled && std::any_of(batch.jobs.begin(),batch.jobs.end(),[](const Job& j){return j.status==E_PENDING;})) {
        nativeThreads=batch.runResponsive(available,[&](Job& j){
            save(j);if(!PainterShaderLoadContinue())cancelled=true;
        },[&](unsigned done,unsigned total){
            PainterShaderLoadProgress(done,total);
            if(!PainterShaderLoadContinue())cancelled=true;
            return !cancelled;
        });
    }
    const u64 compiled=CPU::QPC();
    unsigned failed=batch.failedReads;
    for(auto& j:batch.jobs) {
        if(!cancelled)save(j);
        if(!j.published && !(cancelled && j.status==E_PENDING)) {
            ++failed;Msg("! [painter_shader_load] compile_cache_failed name=%s hr=%08x %s",j.name.c_str(),unsigned(j.status),j.error.c_str());
        }
    }
    clear(s);
    const double ms=1000./double(CPU::qpc_freq);
    Msg("[painter_shader_startup] phase=level result=%s requests=%u local_or_seed=%u menu_saved=%u child_adopted=%u pending_before_wait=%u saved=%u failed=%u fallback_workers=%u discovery_ms=%.1f wait_compile_ms=%.1f publish_ms=%.1f",
        cancelled?"cancelled":"complete",unsigned(ranked.size()),batch.cached,earlySaved,adopted,pendingBefore,saved,failed,nativeThreads,
        (resolved-start)*ms,(compiled-resolved)*ms,(CPU::QPC()-compiled)*ms);
}
