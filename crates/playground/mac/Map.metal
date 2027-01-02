#include <metal_stdlib>
using namespace metal;
#include "Units.h"
#include "Terrain.h"

struct State {
    float2 center, viewport;
    float zoom, scale, extent, mode;
    float fog, health, crowd, jam;
    float4 box, ping;
    float alpha;
    uint slots, trace, dense;
    float4 ack;
};

struct Back { float4 position [[position]]; };
float line(float d,float width) {return 1.0-smoothstep(width,width+1.0,d);}
vertex Back fullPlane(uint i [[vertex_id]]) {
    return {float4(float2(i==1 ? 3 : -1,i==2 ? 3 : -1),0,1)};
}
fragment float4 ground(Back in [[stage_in]], constant State &s [[buffer(0)]],device const uchar* g [[buffer(1)]]) {
    float2 p=(in.position.xy-s.viewport*.5)/s.zoom+s.center;
    float2 ab=abs(p-s.extent*.5)-s.extent*.5;
    float edge=max(ab.x,ab.y)*s.zoom;
    float3 c;
    if(edge>0){
        float dots=length((fract(in.position.xy/(18*s.scale))-.5)*18);
        c=float3(.040,.061,.087)+.055*line(dots,.35);
    }else{
        c=pgGround(p,s.zoom,s.scale,uint(s.mode+.5),g,s.fog>.5,s.jam>.5,s.dense!=0);
    }
    c+=float3(.12,.37,.39)*line(abs(edge),.7*s.scale);
    return float4(c,1.);
}

struct Dot {
    float4 position [[position]];
    float size [[point_size]];
    float4 color;
    float4 data;
    float angle;
    float diameter;
    float tank;
    float mode;
};
inline float2 unpackPosition(uint v) {
    return float2(v&4095u,(v>>12)&4095u);
}

// Same math for every slot. During measurement the eight sampled slots are
// resolved in a compute pass, then consumed directly by the vertex stage.
inline float4 resolveMotion(uint i,constant State &s,device const uint *items,
    device const uint* motion,device const uchar* grid,device const uint* pair,device const uint* pairMotion) {
    uint packed=items[i],old=motion[i],kind=(packed>>24)&7u;
    uint mode=uint(s.mode+.5);

    bool visible=bool(packed & 0x80000000u);
    bool unit=(kind==2u||kind==3u)&&(mode==1u||(mode==3u&&kind==2u));
    bool actor=i<s.slots;
    uint hp=(packed>>27)&7u;
    bool alive=!actor||hp!=0;
    bool history=actor && visible && alive && bool(old & 0x80000000u);
    float2 p=unpackPosition(packed),base=unpackPosition(old);
    if(history) {
        old=pairMotion[i];
        base=unpackPosition(old);
        p=unpackPosition(pair[i]);
        history=bool(old&0x80000000u);
    }
    float2 at=history ? mix(base,p,s.alpha) : p;
    // A unit can still be visible while a cell on its previous route has gone dark.
    bool cut=false;
    bool latestCut=false;
    if(mode==1u && kind==3u && visible && alive) {
        // Test the whole segment against the most recent field. Never advance
        // to a newer endpoint and then backtrack when alpha crosses a fog cell.
        uint2 cell=uint2(base)>>4;
        uint2 tip=uint2(p)>>4;
        uint2 previous=uint2(unpackPosition(motion[i]))>>4;
        latestCut=grid[previous.y*128+previous.x]==0 || grid[tip.y*128+tip.x]==0;
        cut=latestCut || grid[cell.y*128+cell.x]==0;
        if(cut) {
            if(latestCut) {p=unpackPosition(packed);old=motion[i];}
            at=p;
            history=false;
        }
    }
    float angle=0.;
    if(unit) {
        float a=float((old>>24)&127u)*(2*M_PI_F/128);
        float2 delta=p-base;
        if(history && dot(delta,delta)>.001) {
            float b=atan2(delta.y,delta.x);
            float arc=b-a;
            arc-=round(arc/(2*M_PI_F))*(2*M_PI_F);
            angle=a+arc*(cut?1.:s.alpha);
        }else angle=a;
    }

    return float4(at,angle,latestCut?2.:(cut?1.:0.));
}
kernel void resolveProbes(uint k [[thread_position_in_grid]],device const uint* items [[buffer(0)]],
                   constant State &s [[buffer(1)]],device const uint* motion [[buffer(2)]],
                   device float4* probes [[buffer(3)]], device const uchar* grid [[buffer(4)]],
                   device const uint* pair [[buffer(5)]],device const uint* pairMotion [[buffer(6)]]) {
    uint h=s.slots/2;
    uint ids[8]={0,1,s.slots/4,h-1,h,s.slots-1,s.slots/10,s.slots*3/4};
    if(k<8)probes[k]=resolveMotion(ids[k],s,items,motion,grid,pair,pairMotion);
}

vertex Dot markers(uint i [[vertex_id]],device const uint* items [[buffer(0)]],
                   constant State &s [[buffer(1)]],device const uint* motion [[buffer(2)]],
                   device const float4* probes [[buffer(3)]], device const uchar* grid [[buffer(4)]],
                   device const uint* pair [[buffer(5)]],device const uint* pairMotion [[buffer(6)]]) {
    uint packed=items[i],kind=(packed>>24)&7u;
    uint mode=uint(s.mode+.5);
    bool selected=bool(packed & 0x40000000u);
    bool visible=bool(packed & 0x80000000u);
    bool unit=(kind==2u||kind==3u)&&(mode==1u||(mode==3u&&kind==2u));
    bool actor=i<s.slots;
    uint hp=(packed>>27)&7u;
    bool alive=!actor||hp!=0;

    uint h=s.slots/2;
    uint probe=i==0?0:i==1?1:i==s.slots/4?2:i==h-1?3:i==h?4:i==s.slots-1?5:
               i==s.slots/10?6:i==s.slots*3/4?7:8;
    float4 resolved=(s.trace && probe<8) ? probes[probe] :
        resolveMotion(i,s,items,motion,grid,pair,pairMotion);
    float2 at=resolved.xy;
    float angle=resolved.z;
    float2 clip=(at+.5-s.center)*s.zoom*float2(2.,-2.)/s.viewport;
    if(!alive || !visible) clip=float2(4.);
    float z=s.zoom/s.scale;
    bool tank=(mode==1u)&&unit&&((i%max(1u,s.slots/2))%4u==0);
    float r;
    float4 color;
    if(mode==3u){
        if(kind==2u){
            r=clamp(z*(selected?11.5:10.5),selected?6.5:5.5,36.);
            color=float4(.16,.92,.82,1.);
        }else if(kind==1u){
            r=clamp(z*4.4,2.9,11.);
            color=float4(1.,.74,.18,.98);
        }else if(kind==3u){
            r=clamp(z*3.6,2.4,9.5);
            color=float4(.48,.98,.62,.96);
        }else{
            r=clamp(z*3.2,2.1,8.5);
            color=float4(.32,.82,.98,.94);
        }
    }else if(kind==0){
        r=clamp(z*2.2,s.crowd>.5?.7:1.85,5.);
        color=float4(.29,.85,.84,s.crowd>.5?.42:.90);
        if(selected){r=clamp(4.5*z,s.crowd>.5?.95:2.25,7.);color=float4(.79,1.,.50,s.crowd>.5?.50:.82);}
    }else if(kind==1){
        r=clamp(z*(selected?5.5:3.8),s.crowd>.5?2.2:(selected?3.9:3.3),9.);
        color=float4(1.,.68,.20,.97);
    }else if(unit){
        bool dense=s.slots>=20000;
        r=tank?clamp(z*13.,dense?3.4:5.,46.):clamp(z*8.5,dense?2.5:4.,32.);
        color=kind==2?float4(.16,.90,.87,1.):float4(1.,.35,.28,1.);
    }else if(kind<6){
        color=kind==4?float4(.82,1.,.97,.97):float4(1.,.83,.40,.97);
        r=clamp(z*3.3,1.7,9.);
    }else{
        color=float4(1.,.66,.28,.98);r=clamp(z*12.,5.,34.);
    }
    if(mode!=3u && kind>=6)r*=s.ack.z;
    float diameter=max(1.,r*s.scale);
    return {float4(clip,0,1),diameter,color,
            float4(kind,hp*.25,float(selected),float(mode==1u&&s.health>.5&&r>=9.)),
            angle,diameter,float(tank),float(mode)};
}

fragment float4 dotInk(Dot d [[stage_in]],float2 uv [[point_coord]]) {
    uint kind=uint(d.data.x);
    if(uint(d.mode+.5)==3u){
        if(kind==2u)return pgRescuer(uv,d.angle,d.diameter,d.color,d.data.z>.5);
        float r=length(uv-.5);
        if(r>.50&&d.diameter>2.)discard_fragment();
        float aa=clamp(.75/max(d.diameter,1.),.012,.14);
        float edge=d.diameter>2.?(1.-smoothstep(.49-aa,.50,r)):1.;
        if(kind==1u){
            float core=1.-smoothstep(0.,.22,r);
            float rimMask=smoothstep(.32,.42,r);
            float3 col=mix(d.color.rgb,float3(1.,.96,.78),core*.60);
            if(d.diameter>4.5)col=mix(col,float3(.14,.06,.02),rimMask*.85);
            return float4(col,d.color.a*edge);
        }
        if(kind==3u){
            float core=1.-smoothstep(0.,.25,r);
            float rimMask=smoothstep(.36,.44,r);
            float3 col=mix(d.color.rgb,float3(.92,1.,.94),core*.58);
            if(d.diameter>4.5)col=mix(col,float3(.05,.20,.14),rimMask*.55);
            return float4(col,d.color.a*edge);
        }
        float core=1.-smoothstep(0.,.26,r);
        float rimMask=smoothstep(.38,.46,r);
        float3 col=mix(d.color.rgb,float3(.84,.97,1.),core*.35);
        if(d.diameter>4.5)col=mix(col,float3(.05,.15,.22),rimMask*.45);
        return float4(col,d.color.a*edge);
    }
    if(kind==2||kind==3) return pgUnit(uv,d.angle,d.diameter,d.color,d.data.y,d.tank>.5,d.data.z>.5,d.data.w>.5);
    if(kind>=4)return pgEffect(uv,d.angle,kind,d.color);
    float r=length(uv-.5);
    if(r>.50&&d.diameter>2.)discard_fragment();
    if(d.data.z>.5&&d.diameter>6.){
        if(r>.37)return float4(.81,1.,.47,.82);
        if(r>.28)discard_fragment();
    }
    return d.color;
}

fragment float4 overlay(Back in [[stage_in]], constant State &s [[buffer(0)]]) {
    float2 p=in.position.xy;
    if(s.ack.x>0. && p.y<3.*s.scale && abs(p.x-s.viewport.x*.5)<42.*s.scale)
        return float4(s.ack.y>0.?float3(1.,.47,.28):float3(.72,1.,.33),.95);
    if(s.box.z>0.){
        float2 d=abs(p-s.box.xy)-s.box.zw;
        float a=max(d.x,d.y);
        if(a<=1.)return float4(.49,1.,.86,a>=-s.scale?.97:.13);
    }
    if(s.ping.z>0.){
        float2 d=abs(p-s.ping.xy)/s.scale;
        float r=length(d);
        float alpha=max(line(abs(r-(9.+16.*(1.-s.ping.z))),.8),line(min(d.x,d.y),.7)*step(r,7.));
        return float4(s.ping.w>.5?float3(1,.39,.25):float3(.75,1.,.38),alpha*s.ping.z);
    }
    discard_fragment();
    return float4(0.);
}
