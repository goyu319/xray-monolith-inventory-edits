#pragma once
#include "LiveDamageWorker.h"
#include "AnalyticChannelField.h"
#include <algorithm>
#include <cmath>
#include <type_traits>

namespace gfy_live {
// The async continuation job owns the result until it publishes it. Turn that
// job's retained piece into its final immutable packet without copying its rows.
// Original-body jobs and public CPU probe requests leave native_stump_slots at 0.
inline void prepare_native_stump(SeparationOutput& output, unsigned slots) noexcept {
    if (!slots || slots >= gfy_packed::max_child_slots || output.native_stump ||
        !output.error.empty() || output.no_separation || output.pieces.size() < 2) return;
    auto it = std::find_if(output.pieces.begin(),output.pieces.end(),
        [&](const SeparationPiece& p){ return p.component == output.source_component; });
    if (it == output.pieces.end()) return;
    try {
        auto& mesh = it->mesh;
        std::array<bool,gfy_packed::max_child_slots> used{};
        for (const auto& child: mesh.children) {
            if (child.child_index >= used.size() || used[child.child_index]) return;
            used[child.child_index]=true;
        }
        for (auto child: it->retained_accessories) {
            if (child >= slots || used[child]) return;
            used[child]=true;
        }
        const auto& stamp=output.stamp;
        auto stamp_field=[&](const auto& field) {
            using Ref=std::decay_t<decltype(field)>;
            if (!field) return Ref();
            auto copy=std::make_shared<std::remove_const_t<typename Ref::element_type>>(*field);
            copy->identity.cookie=stamp.owner.spawn_cookie;
            copy->identity.generation=stamp.expected_generation;
            copy->identity.revision=stamp.revision;
            return Ref(std::move(copy));
        };
        auto channels=stamp_field(mesh.analytic_channels);
        auto ownership=stamp_field(mesh.skin_ownership);
        auto packet=std::make_shared<gfy_packed::Mesh>();
        // Finish every potentially throwing allocation before moving the result.
        // On a refusal the publisher can use the untouched original path.
        const auto missing=std::count(used.begin(),used.begin()+slots,false);
        mesh.children.reserve(mesh.children.size()+missing);
        static_assert(std::is_nothrow_move_assignable<gfy_packed::Mesh>::value);
        *packet=std::move(mesh);
        packet->analytic_channels=std::move(channels);
        packet->skin_ownership=std::move(ownership);
        for (unsigned slot=0;slot<slots;++slot) if (!used[slot]) {
            gfy_packed::Child empty;
            empty.child_index=empty.material_source_child=static_cast<std::uint16_t>(slot);
            packet->children.push_back(std::move(empty));
        }
        // The owner still validates its live anchor palette after fitting the shells.
        // Weight and bone IDs belong to these immutable rows and can be checked here.
        std::uint64_t weighted=0;
        bool weights_valid=true;
        for(const auto& child:packet->children)for(const auto& v:child.vertices){
            float total=0.f;
            for(unsigned i=0;i<4;++i){
                const float weight=v.weight[i];
                if(!std::isfinite(weight) || (weight<0.f && !gfy_signed_hw::valid4(v.weight,true)))weights_valid=false;
                if(weight==0.f)continue;
                const auto b=v.bone[i];
                if(b>=64)weights_valid=false;else weighted|=std::uint64_t(1)<<b;
                total+=weight;
            }
            if(std::abs(total-1.f)>1e-3f)weights_valid=false;
        }
        output.native_stump_bones=weighted;
        output.native_stump_weights_valid=weights_valid;
        output.native_stump=std::move(packet);
        output.native_stump_slots=slots;
    } catch (const std::bad_alloc&) {
        // Optional preparation. The normal owner admission can still take place.
    }
}
}
