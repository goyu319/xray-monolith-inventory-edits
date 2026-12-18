#pragma once
#include <atomic>
#include <chrono>
#include <cstdio>
#include <condition_variable>
#include <map>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>
#include <string>
#include <array>
// The SDK hides these declarations when older Windows is targeted. Resolve the
// optional API at runtime so the engine still loads on those systems.
#pragma push_macro("NTDDI_VERSION")
#undef NTDDI_VERSION
#define NTDDI_VERSION NTDDI_WIN8
#include <compressapi.h>
#pragma pop_macro("NTDDI_VERSION")

namespace painter_decal_io {
using Bytes = std::vector<unsigned char>;
using Stamp = std::array<unsigned, 7>;
constexpr size_t singleLimit = 4 * 1024 * 1024;
constexpr size_t totalLimit = 64 * 1024 * 1024;
constexpr size_t nameLimit = 4096;

inline bool eligible(const std::string& name)
{
    if (name.size() < 17 || name.size() > 180 || name.compare(0, 11, "wm\\wm_blood") != 0 ||
        name.compare(name.size()-4, 4, ".dds") != 0) return false;
    return name.find_first_not_of("abcdefghijklmnopqrstuvwxyz0123456789_#\\", 0) == name.size()-4;
}

struct CompressionApi {
    HMODULE lib = LoadLibraryExW(L"cabinet.dll", nullptr, LOAD_LIBRARY_SEARCH_SYSTEM32);
    template<class T> T symbol(const char* name) { return lib ? reinterpret_cast<T>(GetProcAddress(lib,name)) : nullptr; }
    decltype(&CreateCompressor) createEncoder = symbol<decltype(createEncoder)>("CreateCompressor");
    decltype(&CreateDecompressor) createDecoder = symbol<decltype(createDecoder)>("CreateDecompressor");
    decltype(&CloseCompressor) closeEncoder = symbol<decltype(closeEncoder)>("CloseCompressor");
    decltype(&CloseDecompressor) closeDecoder = symbol<decltype(closeDecoder)>("CloseDecompressor");
    decltype(&Compress) encode = symbol<decltype(encode)>("Compress");
    decltype(&Decompress) decode = symbol<decltype(decode)>("Decompress");
    bool available() const {return createEncoder && createDecoder && closeEncoder && closeDecoder && encode && decode;}
    // The module reference lives with the process; avoid unloading it from a worker exit.
};
inline const CompressionApi& compression() {static const CompressionApi value;return value;}
struct Codec {
    const CompressionApi& api=compression();
    COMPRESSOR_HANDLE encoder = nullptr;
    DECOMPRESSOR_HANDLE decoder = nullptr;
    ~Codec() { if (encoder) api.closeEncoder(encoder); if (decoder) api.closeDecoder(decoder); }
    bool encode(const Bytes& input, Bytes& out)
    {
        if (!api.available()) return false;
        if (!encoder && !api.createEncoder(COMPRESS_ALGORITHM_XPRESS_HUFF, nullptr, &encoder)) return false;
        SIZE_T actual = 0;
        Bytes buffer(input.size());
        if (!api.encode(encoder, input.data(), input.size(), buffer.data(), buffer.size(), &actual) ||
            !actual || actual>=input.size()) return false;
        Bytes(buffer.begin(), buffer.begin()+actual).swap(out);
        return true;
    }
    bool decode(const Bytes& input, unsigned char* output, size_t count)
    {
        if (!api.available()) return false;
        if (!decoder && !api.createDecoder(COMPRESS_ALGORITHM_XPRESS_HUFF, nullptr, &decoder)) return false;
        SIZE_T actual = 0;
        return api.decode(decoder, input.data(), input.size(), output, count, &actual) && actual == count;
    }
};

struct Entry {
    Stamp stamp{};
    unsigned long long generation = 0;
    size_t size = 0;
    Bytes payload;
};

inline bool headroom()
{
    MEMORYSTATUSEX state{};
    state.dwLength = sizeof(state);
    return GlobalMemoryStatusEx(&state) && state.ullAvailPhys >= 1536ull*1024*1024 &&
           state.ullAvailPageFile >= 1536ull*1024*1024;
}

class Cache {
    CLocatorAPI& fs;
    std::mutex mutex;
    std::condition_variable changed;
    std::thread worker;
    std::map<std::string,std::shared_ptr<const Entry>,std::less<>> entries;
    size_t used = 0;
    using Entries = decltype(entries);
    void discard(std::unique_lock<std::mutex>& guard)
    {
        Entries gone;
        entries.swap(gone); used=0;
        guard.unlock(); gone.clear(); guard.lock();
    }
    std::string names;
    size_t revision = 0;
    bool closing = false;
    bool finished = false;
    std::atomic<size_t> served{0};
    using Epoch = unsigned long long;
    std::atomic<Epoch> generation{0};
    std::atomic<bool> enabled{false};

    void run()
    {
        SetThreadPriority(GetCurrentThread(), THREAD_MODE_BACKGROUND_BEGIN);
        Codec codec;
        size_t completed = 0;
        std::string previous;
        for (;;) {
            std::string next;
            {
                std::unique_lock<std::mutex> guard(mutex);
                while (!closing && completed==revision) {
                    if (entries.empty()) changed.wait(guard);
                    else if (changed.wait_for(guard,std::chrono::seconds(10))==std::cv_status::timeout && !headroom())
                        discard(guard);
                }
                if (closing) break;
                completed = revision;
                next = names;
                if (next!=previous) {previous=next; discard(guard);}
                if (next.empty()) continue;
            }
            size_t start=0;
            for (size_t i=0; i<nameLimit && start<next.size(); ++i) {
                size_t end=next.find('\n',start);
                if (end==std::string::npos) end=next.size();
                const std::string name=next.substr(start,end-start);
                start=end+1;
                if (!eligible(name)) continue;
                try {
                    {
                        std::lock_guard<std::mutex> guard(mutex);
                        if (closing || completed != revision || totalLimit-used<65536) break;
                    }
                    if ((!i || !(i%16)) && !headroom()) {
                        std::unique_lock<std::mutex> guard(mutex);
                        discard(guard);
                        break;
                    }
                    string_path resolved;
                    fs.update_path(resolved,"$game_textures$",name.c_str());
                    const Epoch epoch=generation.load(std::memory_order_acquire);
                    Stamp stamp{};
                    if (!fs.file_provider_stamp(resolved,stamp) || !stamp[4] || stamp[4]>singleLimit) continue;
                    {
                        std::lock_guard<std::mutex> guard(mutex);
                        const auto old=entries.find(resolved);
                        if (old!=entries.end() && old->second->stamp==stamp && old->second->generation==epoch) continue;
                    }
                    Bytes raw;
                    if (!fs.read_optional_blob(nullptr,resolved,singleLimit,raw) || raw.size()!=stamp[4]) continue;
                    auto row=std::make_shared<Entry>();
                    row->stamp=stamp; row->generation=epoch; row->size=raw.size();
                    if (!codec.encode(raw,row->payload)) row->payload=std::move(raw);
                    Stamp after{};
                    if (!fs.file_provider_stamp(resolved,after) || after!=stamp || generation.load()!=epoch) continue;
                    std::shared_ptr<const Entry> replaced;
                    std::lock_guard<std::mutex> guard(mutex);
                    if (closing || revision!=completed) break;
                    auto old=entries.find(resolved);
                    if (old!=entries.end()) { used-=old->second->payload.capacity(); replaced=std::move(old->second); entries.erase(old); }
                    if (row->payload.capacity()<=totalLimit-used) {
                        used+=row->payload.capacity();
                        entries.emplace(resolved,std::move(row));
                    }
                } catch (const std::bad_alloc&) { break; }
            }
            std::lock_guard<std::mutex> done(mutex);
            if (completed==revision) finished=true;
        }
        SetThreadPriority(GetCurrentThread(), THREAD_MODE_BACKGROUND_END);
    }
public:
    explicit Cache(CLocatorAPI& locator):fs(locator){}
    ~Cache(){stop();}
    void invalidate() { generation.fetch_add(1,std::memory_order_release); }
    void request(const char* list)
    {
        const size_t n=list ? strnlen(list,512*1024+1) : 0;
        if (n>512*1024) return;
        std::lock_guard<std::mutex> guard(mutex);
        if (closing || (!n && !worker.joinable())) return;
        // Recheck winning providers on each level, even for an identical selection.
        if (n && !worker.joinable()) worker=std::thread([this]{
            try {run();} catch (...) {enabled=false;}
        });
        names.assign(list ? list : "",n);
        enabled.store(n!=0,std::memory_order_release);
        finished=false; served=0;
        ++revision; changed.notify_one();
    }
    void stop()
    {
        {
            std::lock_guard<std::mutex> guard(mutex);
            closing=true; enabled=false; changed.notify_one();
        }
        if (worker.joinable()) worker.join();
        std::lock_guard<std::mutex> guard(mutex);
        entries.clear(); used=0; revision=0; names.clear(); closing=false;
    }
    const char* status() {
        if (!enabled.load(std::memory_order_acquire)) return "off";
        std::unique_lock<std::mutex> guard(mutex,std::try_to_lock);
        if (!guard.owns_lock()) return "updating";
        thread_local char line[128];
        std::snprintf(line,sizeof(line),"worker=%s files=%zu payload_bytes=%zu reads_from_ram=%zu",
            finished ? "finished" : "reading",entries.size(),used,served.load(std::memory_order_relaxed));
        return line;
    }
    bool read(const char* resolved, Bytes& output)
    {
        if (!enabled.load(std::memory_order_acquire) || !resolved) return false;
        std::shared_ptr<const Entry> row;
        {
            std::lock_guard<std::mutex> guard(mutex);
            const auto it=entries.find(resolved);
            if (it==entries.end()) return false;
            row=it->second;
        }
        Stamp stamp{};
        if (!fs.file_provider_stamp(resolved,stamp) || row->stamp!=stamp ||
            row->generation!=generation.load(std::memory_order_acquire)) return false;
        try {
            if (row->payload.size()==row->size) { output=row->payload; served.fetch_add(1,std::memory_order_relaxed); return true; }
            // The source bytes live in bounded process memory. Never call into D3D here.
            Codec codec;
            output.resize(row->size);
            if (codec.decode(row->payload,output.data(),output.size())) {served.fetch_add(1,std::memory_order_relaxed); return true;}
        } catch (const std::bad_alloc&) {}
        output.clear();
        return false;
    }
};
}
