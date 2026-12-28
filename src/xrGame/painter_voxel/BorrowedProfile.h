#pragma once
// GOYU (2026-12-28): body data for a model that has no baked profile of its own, borrowed from a baked model on the same skeleton.
// Sw1zzy's Gear wraps the GFY bodies: same 47 bones and bind pose, the clothes within a centimetre or two of the originals, but new
// heads and gear, 5670 files in all. The anatomy, the cut field and the native physics of the original body are taken as they are;
// everything that describes the drawn surface (source geometry, shading, child map, surface bindings) is made here from the model.
// Standard library only: runs on the preparation thread, and in the offline test.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <string>
#include <unordered_map>
#include <vector>
namespace gfy_live { namespace borrowed_profile {
using Bytes=std::vector<std::uint8_t>;
struct Input {
    const Bytes* ogf{};                  // the model as the renderer loads it
    std::array<std::uint8_t,32> identity{}; // its digest: the new source hash
    Bytes *source_geometry{},*source_shading{},*source_children{},*occlusion_geometry{},*accessory_surfaces{}; // base in, own out
    Bytes *surface_bindings{},*physics_elements{},*bone_frames{},*coat_roots{}; // coat_roots: null when the base has none
};
struct Report {std::uint32_t children{},vertices{},faces{},gear_children{};std::uint32_t rooted{};float bound_max{},fit{};}; // fit: share of the body within 5 cm of the original's
namespace detail {
template<class T> T get(const std::uint8_t*p){T v;std::memcpy(&v,p,sizeof v);return v;}
template<class T> void put(Bytes&b,const T&v){const auto at=b.size();b.resize(at+sizeof v);std::memcpy(b.data()+at,&v,sizeof v);}
struct Span {const std::uint8_t*data{};std::size_t size{};};
inline bool chunk(Span s,std::uint32_t id,Span&out){
    std::size_t at=0;
    while(s.size-at>=8){const auto type=get<std::uint32_t>(s.data+at),bytes=get<std::uint32_t>(s.data+at+4);at+=8;
        if(bytes>s.size-at)return false;
        if((type&0x7fffffffu)==id){if(type&0x80000000u)return false;out={s.data+at,bytes};return true;}
        at+=bytes;}
    return false;}
#pragma pack(push,1)
struct Vertex {float p[3],uv[2];std::uint16_t bone[4];float weight[4];};
struct Shade {float n[3],t[3],b[3];};
struct Bind {double point[3];float distance;std::uint32_t face;};
#pragma pack(pop)
static_assert(sizeof(Vertex)==44&&sizeof(Shade)==36&&sizeof(Bind)==32,"profile rows");
struct Child {std::vector<Vertex> v;std::vector<Shade> s;std::vector<std::array<std::uint32_t,3>> f;bool gear{};};
inline std::uint16_t dominant(const Vertex&v){unsigned b=0;for(unsigned k=1;k<4;++k)if(v.weight[k]>v.weight[b])b=k;return v.bone[b];}
inline const char* readChild(Span data,std::uint32_t bones,Child&out){
    Span verts,index,texture;
    if(!chunk(data,3,verts)||verts.size<8||!chunk(data,4,index)||index.size<4)return "child_chunks";
    const auto type=get<std::uint32_t>(verts.data),n=get<std::uint32_t>(verts.data+4);
    const std::uint32_t links=type&&type%0x12071980u==0?type/0x12071980u:type;
    if(links<1||links>4||!n||n>65536)return "child_vertex_format";
    static const std::size_t strides[]={0,60,64,70,76};const std::size_t stride=strides[links];
    if(verts.size<8+stride*n)return "child_vertex_size";
    out.v.resize(n);out.s.resize(n);
    for(std::uint32_t i=0;i<n;++i){const auto*p=verts.data+8+stride*i;Vertex&v=out.v[i];v={};
        if(links>1){for(unsigned k=0;k<links;++k)v.bone[k]=get<std::uint16_t>(p+2*k);p+=2*links;}
        std::memcpy(v.p,p,12);std::memcpy(&out.s[i],p+12,36);p+=48;
        if(links==1){std::memcpy(v.uv,p,8);const auto b=get<std::uint32_t>(p+8);if(b>=bones)return "child_bone";v.bone[0]=std::uint16_t(b);v.weight[0]=1;}
        else{float w[4]={};
            if(links==2){w[1]=get<float>(p);w[0]=1.f-w[1];}
            else{float rest=1.f;for(unsigned k=0;k+1<links;++k){w[k]=get<float>(p+4*k);rest-=w[k];}w[links-1]=rest;}
            std::memcpy(v.uv,p+4*(links-1),8);
            double sum=0;for(unsigned k=0;k<links;++k){if(!std::isfinite(w[k]))return "child_weight";w[k]=(std::max)(0.f,w[k]);sum+=w[k];if(v.bone[k]>=bones)return "child_bone";}
            if(!(sum>1e-3))return "child_weight";
            for(unsigned k=0;k<links;++k)v.weight[k]=float(w[k]/sum);}
        for(float x:v.p)if(!std::isfinite(x)||std::abs(x)>10.f)return "child_position";
        for(float x:v.uv)if(!std::isfinite(x))return "child_uv";
        const float*basis=out.s[i].n;for(unsigned k=0;k<9;++k)if(!std::isfinite(basis[k]))return "child_basis";}
    const auto count=get<std::uint32_t>(index.data);std::size_t first=0,used=count;
    if(count%3||index.size<4+2ull*count)return "child_indices";
    Span swi;if(chunk(data,6,swi)&&swi.size>=28){ // progressive mesh: window 0 is the full model, as the renderer draws it
        const auto offset=get<std::uint32_t>(swi.data+20);const auto tris=get<std::uint16_t>(swi.data+24);
        if(get<std::uint32_t>(swi.data+16)&&std::size_t(offset)+3ull*tris<=count){first=offset;used=3ull*tris;}}
    out.f.resize(used/3);
    for(std::size_t i=0;i<used;++i){const auto id=get<std::uint16_t>(index.data+4+2*(first+i));if(id>=n)return "child_index_range";out.f[i/3][i%3]=id;}
    if(chunk(data,2,texture)){std::string name(reinterpret_cast<const char*>(texture.data),strnlen(reinterpret_cast<const char*>(texture.data),texture.size));
        for(auto&c:name)if(c>='A'&&c<='Z')c=char(c-'A'+'a');
        const auto slash=name.find_last_of('\\');const auto leaf=slash==std::string::npos?name:name.substr(slash+1);
        out.gear=leaf.find("eye")!=std::string::npos||leaf.find("glaz")!=std::string::npos;}
    return out.f.empty()?"child_empty":nullptr;}
struct Surface {Bytes geometry,shading,children,bindings;};
}
// nullptr: the blobs of `in` now describe the model. Otherwise the reason, blobs unchanged.
inline const char* build(Input in,std::uint32_t&child_count,Report*report=nullptr){
    using namespace detail;
    const Bytes&base=*in.source_geometry;
    if(base.size()<20||(std::memcmp(base.data(),"VXHEAD01",8)&&std::memcmp(base.data(),"VXHEAD02",8)))return "base_geometry";
    const auto bv=get<std::uint32_t>(base.data()+8),bf=get<std::uint32_t>(base.data()+12),bones=get<std::uint32_t>(base.data()+16);
    if(!bv||base.size()!=20+44ull*bv+12ull*bf)return "base_geometry_size";
    const Bytes&bind=*in.surface_bindings;
    if(bind.size()!=52+32ull*bv||std::memcmp(bind.data(),"VXATTCH1",8))return "base_bindings";
    for(const auto*b:{in.physics_elements,in.bone_frames})if(b->size()<76)return "base_physics";
    // A long coat's vertices hang from the trunk, not from the leg they cover (VXROOT01): the root of the nearest original vertex.
    std::vector<std::uint32_t> rootOf;
    if(in.coat_roots){const Bytes&c=*in.coat_roots;
        if(c.size()<52||std::memcmp(c.data(),"VXROOT01",8)||get<std::uint32_t>(c.data()+40)!=bv||get<std::uint32_t>(c.data()+44)!=bf)return "base_coat_roots";
        const auto n=get<std::uint32_t>(c.data()+48);if(c.size()!=52+28ull*n+bf)return "base_coat_roots";
        rootOf.assign(bv,~0u);for(std::uint32_t i=0;i<n;++i){const auto id=get<std::uint32_t>(c.data()+52+28ull*i);if(id>=bv)return "base_coat_roots";rootOf[id]=i;}}
    const Span file{in.ogf->data(),in.ogf->size()};Span kids,names;
    if(!chunk(file,9,kids)||!chunk(file,13,names)||names.size<4)return "model_chunks";
    if(get<std::uint32_t>(names.data)!=bones)return "bone_count";
    std::vector<Child> children;Span one;
    while(chunk(kids,std::uint32_t(children.size()),one)){if(children.size()>=64)return "child_count";
        Child c;if(const char*why=readChild(one,bones,c))return why;children.push_back(std::move(c));}
    if(children.empty())return "child_count";
    std::vector<Vertex> bodyV(bv);std::memcpy(bodyV.data(),base.data()+20,44ull*bv);
    std::vector<Bind> bodyB(bv);std::memcpy(bodyB.data(),bind.data()+52,32ull*bv);
    // The cut field is only known to cover the original surface: a child reaching past it joins as gear (GearBody.h then
    // merges it when the field does hold it).
    float lo[3]={1e9f,1e9f,1e9f},hi[3]={-1e9f,-1e9f,-1e9f};
    for(const auto&v:bodyV)for(int a=0;a<3;++a){lo[a]=(std::min)(lo[a],v.p[a]);hi[a]=(std::max)(hi[a],v.p[a]);}
    bool body=false;
    for(auto&c:children){for(const auto&v:c.v)for(int a=0;a<3;++a)if(v.p[a]<lo[a]||v.p[a]>hi[a])c.gear=true;body=body||!c.gear;}
    if(!body)return "no_body_child";
    // Nearest original vertex, one on another bone counting 3 cm farther: a pouch keeps to the limb that carries it.
    constexpr float cell=.03f,other=.03f;
    auto key=[](int x,int y,int z){return (std::uint64_t(std::uint32_t(x)&0x1fffff)<<42)|(std::uint64_t(std::uint32_t(y)&0x1fffff)<<21)|(std::uint32_t(z)&0x1fffff);};
    auto at=[&](float x){return int(std::floor(x/cell));};
    std::unordered_map<std::uint64_t,std::vector<std::uint32_t>> grid;grid.reserve(bv/4);
    std::vector<std::uint16_t> main(bv);
    for(std::uint32_t i=0;i<bv;++i){main[i]=dominant(bodyV[i]);grid[key(at(bodyV[i].p[0]),at(bodyV[i].p[1]),at(bodyV[i].p[2]))].push_back(i);}
    auto nearest=[&](const Vertex&v){const auto bone=dominant(v);float best=1e9f;std::uint32_t found=~0u;const int c[3]={at(v.p[0]),at(v.p[1]),at(v.p[2])};
        auto test=[&](std::uint32_t i){float d=0;for(int a=0;a<3;++a){const float e=v.p[a]-bodyV[i].p[a];d+=e*e;}d=std::sqrt(d)+(main[i]==bone?0:other);if(d<best){best=d;found=i;}};
        for(int r=0;r<=14&&best>cell*float(r-1);++r)for(int x=-r;x<=r;++x)for(int y=-r;y<=r;++y){const bool face=std::abs(x)==r||std::abs(y)==r;
            for(int z=-r;z<=r;z+=face||!r?1:2*r){const auto it=grid.find(key(c[0]+x,c[1]+y,c[2]+z));if(it!=grid.end())for(const auto i:it->second)test(i);}}
        if(found==~0u)for(std::uint32_t i=0;i<bv;++i)test(i);
        return found;};
    float boundMax=0;std::size_t close=0,counted=0;
    std::vector<std::uint32_t> rootRows;std::vector<std::uint8_t> rooted; // body surface only: (new vertex, base row) pairs, per-vertex flags
    auto surface=[&](bool gear){Surface o;std::uint32_t nv=0,nf=0;
        for(const auto&c:children)if(c.gear==gear){nv+=std::uint32_t(c.v.size());nf+=std::uint32_t(c.f.size());}
        auto magic=[](Bytes&b,const char*m){b.insert(b.end(),m,m+8);};
        magic(o.geometry,"VXHEAD01");put(o.geometry,nv);put(o.geometry,nf);put(o.geometry,bones);o.geometry.reserve(20+44ull*nv+12ull*nf);
        magic(o.shading,"VXSHAD01");put(o.shading,nv);o.shading.reserve(12+36ull*nv);
        magic(o.children,"VXCHLD01");put(o.children,nf);o.children.reserve(12+6ull*nf);
        magic(o.bindings,"VXATTCH1");o.bindings.insert(o.bindings.end(),in.identity.begin(),in.identity.end());put(o.bindings,nv);put(o.bindings,nf);put(o.bindings,bones);
        o.bindings.reserve(52+32ull*nv);
        for(const auto&c:children)if(c.gear==gear){for(const auto&v:c.v)put(o.geometry,v);for(const auto&s:c.s)put(o.shading,s);
            for(const auto&v:c.v){const auto from=nearest(v);Bind b=bodyB[from];double d=0;
                if(!gear){float e=0;for(int a=0;a<3;++a){const float x=v.p[a]-bodyV[from].p[a];e+=x*x;}close+=e<.05f*.05f;++counted;
                    if(!rootOf.empty()){rooted.push_back(rootOf[from]!=~0u);if(rooted.back()){rootRows.push_back(std::uint32_t(rooted.size()-1));rootRows.push_back(rootOf[from]);}}}
                for(int a=0;a<3;++a){const double e=double(v.p[a])-b.point[a];d+=e*e;}
                b.distance=float(std::sqrt(d));boundMax=(std::max)(boundMax,b.distance);put(o.bindings,b);}}
        std::uint32_t first=0;std::uint16_t id=0;
        for(const auto&c:children){if(c.gear==gear){for(std::uint32_t f=0;f<c.f.size();++f){for(auto v:c.f[f])put(o.geometry,std::uint32_t(v+first));put(o.children,id);put(o.children,f);}
            first+=std::uint32_t(c.v.size());}++id;}
        return o;};
    Surface own=surface(false),gear=surface(true);
    if(get<std::uint32_t>(own.geometry.data()+8)>300000)return "vertex_count";
    for(std::size_t i=52;i<own.bindings.size();i+=32)if(get<float>(own.bindings.data()+i+24)>.35f)return "surface_beyond_35cm";
    if(boundMax>2.f)return "gear_beyond_2m";
    const float fit=counted?float(close)/float(counted):0.f;
    if(report){report->fit=fit;report->bound_max=boundMax;}
    if(fit<.6f)return "body_does_not_fit";
    Bytes roots;
    if(in.coat_roots){const Bytes&c=*in.coat_roots;const char*magic="VXROOT01";roots.insert(roots.end(),magic,magic+8);roots.insert(roots.end(),in.identity.begin(),in.identity.end());
        const auto nf=get<std::uint32_t>(own.geometry.data()+12),nv=std::uint32_t(rooted.size());put(roots,nv);put(roots,nf);put(roots,std::uint32_t(rootRows.size()/2));
        for(std::size_t i=0;i<rootRows.size();i+=2){put(roots,rootRows[i]);const auto*point=c.data()+52+28ull*rootRows[i+1]+4;roots.insert(roots.end(),point,point+24);}
        for(std::uint32_t f=0;f<nf;++f){const auto*face=own.geometry.data()+20+44ull*nv+12ull*f;std::uint8_t any=0;
            for(int k=0;k<3;++k)any|=rooted[get<std::uint32_t>(face+4*k)];roots.push_back(any);}}
    Bytes extra;const char*geom="VXGEOM01";extra.insert(extra.end(),geom,geom+8);extra.insert(extra.end(),in.identity.begin(),in.identity.end());
    for(const auto*b:{&gear.geometry,&gear.shading,&gear.children,&gear.bindings})put(extra,std::uint32_t(b->size()));
    for(const auto*b:{&gear.geometry,&gear.shading,&gear.children,&gear.bindings})extra.insert(extra.end(),b->begin(),b->end());
    child_count=std::uint32_t(children.size());
    if(report){report->children=child_count;report->vertices=get<std::uint32_t>(own.geometry.data()+8);report->faces=get<std::uint32_t>(own.geometry.data()+12);
        for(const auto&c:children)report->gear_children+=c.gear;report->rooted=std::uint32_t(rootRows.size()/2);}
    *in.source_geometry=std::move(own.geometry);*in.source_shading=std::move(own.shading);*in.source_children=std::move(own.children);
    *in.surface_bindings=std::move(own.bindings);*in.accessory_surfaces=std::move(extra);*in.occlusion_geometry=std::move(gear.geometry);
    if(in.coat_roots)*in.coat_roots=std::move(roots);
    for(auto*b:{in.physics_elements,in.bone_frames})std::copy(in.identity.begin(),in.identity.end(),b->begin()+8);
    return nullptr;
}
}}
