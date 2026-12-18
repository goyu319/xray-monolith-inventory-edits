#pragma once
#include <atomic>
#include <cstring>
#include <map>
#include <memory>
#include <vector>
#include <string>

// Only raw geometry is retained. The model pool still creates its usual visuals,
// shaders, collision shapes and instances on the first use of a given model.
namespace PainterDebrisSource {
using Bytes = std::vector<u8>;
using Table = std::map<std::string, Bytes, std::less<>>;
using Snapshot = std::shared_ptr<const Table>;

inline Snapshot& published()
{
    static Snapshot value;
    return value;
}

inline void clear()
{
    std::atomic_store(&published(), Snapshot{});
}

inline std::shared_ptr<const Bytes> find(const char* model, const char* resolvedPath)
{
    constexpr char prefix[] = "painter\\physics_debris\\";
    if (std::strncmp(model, prefix, sizeof(prefix) - 1) != 0) return {};
    const auto table = std::atomic_load(&published());
    if (!table) return {};
    const auto it = table->find(resolvedPath);
    if (it == table->end()) return {};
    return std::shared_ptr<const Bytes>(table, &it->second);
}

// Called by the existing model-prefetch worker. Level::Load joins it before play.
// The locator selects the currently served loose or packed file on each load.
inline void warm()
{
    constexpr std::size_t maxBytes = 24u * 1024u * 1024u;
    constexpr std::size_t maxFiles = 2048;
    clear();
    try {
        string_path dir;
        FS.update_path(dir, "$game_meshes$", "painter\\physics_debris\\");
        FS_FileSet files;
        FS.file_list(files, dir, FS_ListFiles | FS_RootOnly, "*.ogf");
        if (files.empty()) return;
        auto table = std::make_shared<Table>();
        std::size_t used = 0;
        for (const auto& file : files) {
            if (table->size() >= maxFiles) break;
            if (file.size <= 0 || std::size_t(file.size) > maxBytes - used) continue;
            string_path path;
            strconcat(sizeof(path), path, dir, file.name.c_str());
            Bytes bytes;
            if (!FS.read_optional_blob(nullptr, path, file.size, bytes) || bytes.size() != file.size)
                continue;
            table->emplace(path, std::move(bytes));
            used += file.size;
        }
        std::atomic_store(&published(), Snapshot(std::move(table)));
    } catch (const std::bad_alloc&) {
        // Read-ahead is optional. The normal loader remains available.
    }
}
} // namespace PainterDebrisSource