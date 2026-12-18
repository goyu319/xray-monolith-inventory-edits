#pragma once
#include <set>
#include <string>
#include <utility>

// One detail shader load fixes the renderer configuration and source snapshot.
// Clear on every load so a repaired include, source edit or renderer reset retries.
// Successful programs remain owned/cached by the ordinary resource manager.
class PainterGrassShaderFailures
{
    std::set<std::pair<std::string, int>> failures;
public:
    void clear() { failures.clear(); }
    bool contains(const char* source, int skinning) const
    { return failures.find({source, skinning}) != failures.end(); }
    void remember(const char* source, int skinning)
    { failures.emplace(source, skinning); }
};
