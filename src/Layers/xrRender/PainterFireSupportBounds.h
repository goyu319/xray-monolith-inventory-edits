#pragma once
// Fuel-space bounds in metres. Animated take dimensions never enlarge this region.
namespace PainterFireSupport
{
inline float low(float a,float b){return a<b?a:b;}
inline float high(float a,float b){return a>b?a:b;}
inline float clamp(float a,float lo,float hi){return high(lo,low(a,hi));}
template<class Box,class Vec>
bool contact(const Box& box,const Vec& p,float reach)
{
    if(!(box.max.x>box.min.x && box.max.y>box.min.y && box.max.z>box.min.z))return false;
    const float x=p.x-clamp(p.x,box.min.x,box.max.x);
    const float y=p.y-clamp(p.y,box.min.y,box.max.y);
    const float z=p.z-clamp(p.z,box.min.z,box.max.z);
    return x*x+y*y+z*z<=reach*reach;
}
template<class Box,class Vec>
bool local(const Box& leaf,const Vec& p,float span,Box& box)
{
    if(!contact(leaf,p,.35f) || !(span>.05f))return false;
    const float x=clamp(p.x,leaf.min.x,leaf.max.x);
    const float y=clamp(p.y,leaf.min.y,leaf.max.y);
    const float z=clamp(p.z,leaf.min.z,leaf.max.z);
    box=leaf;
    box.min.x=high(leaf.min.x,x-.5f*span);box.max.x=low(leaf.max.x,x+.5f*span);
    box.min.z=high(leaf.min.z,z-.5f*span);box.max.z=low(leaf.max.z,z+.5f*span);
    box.min.y=high(leaf.min.y,y-.25f*span);box.max.y=low(leaf.max.y,y+.75f*span);
    return box.max.x-box.min.x>.025f && box.max.y-box.min.y>.025f && box.max.z-box.min.z>.025f;
}
template<class Box>
void dimensions(const Box& box,float growth,float& x,float& y,float& z,float& w,float& h,float& d)
{
    const float k=clamp(growth,0.f,1.f);
    w=(box.max.x-box.min.x)*k;h=(box.max.y-box.min.y)*k;d=(box.max.z-box.min.z)*k;
    x=.5f*(box.min.x+box.max.x-w);y=box.min.y;z=.5f*(box.min.z+box.max.z-d);
}
}
