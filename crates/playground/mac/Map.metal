#include <metal_stdlib>
using namespace metal;

struct State {
    float2 center;
    float2 viewport;
    float zoom, scale, extent, mode;
    float fog, health, crowd, jam;
    float4 box;
    float4 ping;
};

struct Back { float4 position [[position]]; };
float rnd(float2 p) {
    float3 q=fract(float3(p.xyx)*float3(.1031,.11369,.13787));
    q+=dot(q,q.yzx+19.19);
    return fract((q.x+q.y)*q.z);
}
float noise(float2 p) {
    float2 a=floor(p), b=fract(p);
    b=b*b*(3-2*b);
    return mix(mix(rnd(a),rnd(a+float2(1,0)),b.x),mix(rnd(a+float2(0,1)),rnd(a+1),b.x),b.y);
}
float line(float d, float width) { return 1.0-smoothstep(width,width+1.0,d); }

vertex Back fullPlane(uint i [[vertex_id]]) {
    return { float4(float2(i==1 ? 3.0 : -1.0,i==2 ? 3.0 : -1.0),0.,1.) };
}
fragment float4 ground(Back in [[stage_in]], constant State &s [[buffer(0)]], device const uchar* g [[buffer(1)]]) {
    float2 uv=in.position.xy/s.viewport;
    float2 p=(in.position.xy-s.viewport*.5)/s.zoom+s.center;
    float2 ab=abs(p-s.extent*.5)-s.extent*.5;
    float edge=max(ab.x,ab.y)*s.zoom;
    float3 c=float3(.040,.061,.087);
    float dots=length((fract(in.position.xy/(18*s.scale))-.5)*18);
    if(edge>0){
        c+=.055*line(dots,.35)+float3(.12,.46,.48)*line(edge,.75*s.scale);
        return float4(c,1);
    }
    if(s.mode==1){
        float h=noise(p/205)*.57+noise(p/97)*.27+noise(p/37)*.16;
        float iso=abs(fract(h*13)-.5);
        float grid=0.5-max(abs(fract(p/128)-.5).x,abs(fract(p/128)-.5).y);
        c=mix(float3(.056,.095,.122),float3(.129,.222,.232),h);
        c+=float3(.027,.045,.043)*line(iso*25,.2)+float3(.043,.063,.070)*line(grid*128*s.zoom,.3);
        c+=float3(.05,.02,-.007)*smoothstep(-100.,100.,p.x-s.extent*.5);
        if(s.fog>.5) {
            uint2 f=uint2(clamp(floor(p/16),0.0,127.0));
            float vis=float(g[f.y*128+f.x])/255.;
            c=mix(c*.36,c,vis);
        }
    }else{
        bool city=s.mode==0;
        float tile=city?32.:128.;
        float2 k=p/tile-(city?.5:0.);
        float2 cell=floor(k);
        float2 v=fract(k);
        float d=.5-max(abs(v.x-.5),abs(v.y-.5));
        float zone=rnd(cell);
        c=float3(.071,.108,.150);
        float3 building=mix(float3(.10,.148,.202),float3(.155,.240,.299),rnd(floor(k*3.)));
        if(zone>.88) building=mix(float3(.082,.207,.199),float3(.060,.155,.154),rnd(floor(k*7)));
        if(zone<.085) building=float3(.092,.145,.175);
        float2 lots=abs(fract(k*(city?2.0:4.0))-.5);
        float alley=.5-max(lots.x,lots.y);
        float lod=smoothstep(11.,24.,s.zoom*tile);
        float alt=step(.06,alley);
        float filled=smoothstep(.075,.11,d);
        c=mix(c,building*(.96+.04*zone),filled*mix(1.,alt,lod));
        float artery=.5-max(abs(fract(k/5.)-.5).x,abs(fract(k/5.)-.5).y);
        c+=float3(.074,.092,.106)*line(d*s.zoom*tile,.22*s.scale);
        c+=float3(.057,.120,.133)*line(artery*s.zoom*tile*5,.56*s.scale);
        if(city){
            uint2 index=uint2(clamp(floor(p/tile),0.,99.));
            float q=float(g[index.y*100+index.x]);
            float heat=smoothstep(12.,105.,q);
            float spot=1.-smoothstep(.055,.5,length(fract(p/tile)-.5));
            c=mix(c,float3(.94,.49,.19),heat*spot*.60);
        }
        if(s.jam>.5) {
            float r=length(p-s.extent*.5);
            c+=float3(.360,.120,.03)*(line(abs(r-112)*s.zoom,1.)+.3*(1.-smoothstep(0.,150.,r)));
        }
    }
    c*=1.0-.16*dot(uv-.5,uv-.5);
    c+=float3(.15,.4,.41)*line(abs(edge),.5*s.scale);
    return float4(c,1);
}

struct Dot {float4 p [[position]]; float size [[point_size]]; float4 tint; float4 data;};
vertex Dot markers(uint i [[vertex_id]], device const uint* items [[buffer(0)]],constant State &s [[buffer(1)]]) {
    uint packed=items[i];
    float2 world=float2(packed&4095u,(packed>>12)&4095u)+.5;
    float2 screen=(world-s.center)*s.zoom;
    uint type=(packed>>24)&7u;
    bool sel=(packed&0x40000000u)!=0;
    bool seen=(packed&0x80000000u)!=0;
    bool unit=type==2||type==3;
    float2 clip=screen*float2(2.,-2.)/s.viewport;
    float z=s.zoom/s.scale;
    float r;
    float4 color;
    if(type==0) {
        color=float4(.29,.85,.84,s.crowd>.5?.42:.90);
        r=clamp(2.0*z, s.crowd>.5?.7:1.85,5.);
    }else if(type==1){
        color=float4(1.,.714,.265,.99);r=clamp(3.8*z,3.3,8.);
    }else if(unit){
        color=type==2?float4(.16,.88,.87,1):float4(1.,.351,.302,1);
        r=clamp(z*10,4.,28.);
    }else if(type<6){
        color=type==4?float4(.87,1.,.99,.98):float4(1.,.82,.47,.99);
        r=clamp(z*3,1.9,8.);
    }else{
        color=float4(1,.72,.32,.96);r=clamp(z*11,6.,29.);
    }
    if(!seen&&s.fog>.5&&s.mode==1)clip=float2(4);
    // At map scale a fixed highlight floods the streets. Keep vehicle cores amber
    // and only grow the ring at close zoom. Selection does not cull actors.
    if(sel){
        if(unit){
            color=float4(.85,1.,.44,.98);
            r=max(r,5.);
        } else if(type==1){
            color=float4(1.,.66,.17,1.);
            r=clamp(5.5*z,3.9,10.);
        } else {
            color=float4(.79,1.,.50,s.crowd>.5?.50:.82);
            r=clamp(4.5*z,s.crowd>.5?.95:2.25,7.);
        }
    }
    float hp=((packed>>27)&7u)*.25;
    return {float4(clip,0,1),max(1.,r*s.scale),color,float4(type,hp,float(sel),float(s.health>.5&&unit&&r>=9.))};
}
fragment float4 dotInk(Dot d [[stage_in]],float2 uv [[point_coord]]) {
    float2 p=uv-.5;
    float r=length(p);
    int t=int(d.data.x);
    if(d.data.w>.5&&uv.y<.17) {
        if(uv.x<.06||uv.x>.94)discard_fragment();
        return uv.x<(.06+d.data.y*.88)?float4(d.data.y<.5?float3(1,.67,.22):float3(.64,.96,.54),1):float4(.03,.06,.08,.90);
    }
    if(t==2||t==3){
        if(d.data.w>.5)p.y-=.07;
        if(abs(p.x)+abs(p.y)>.48)discard_fragment();
        return d.tint;
    }
    if(t>=6){
        if(r>.49)discard_fragment();
        return float4(d.tint.rgb,clamp(1.0-abs(r-.32)*6.,.0,1.));
    }
    if(r>.50&&d.size>2.)discard_fragment();
    if(d.data.z>.5 && d.size>6.){
        if(r>.37)return float4(.81,1.,.47,.82);
        if(r>.28)discard_fragment();
    }
    return d.tint;
}
fragment float4 overlay(Back in [[stage_in]], constant State &s [[buffer(0)]]) {
    float2 p=in.position.xy;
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
