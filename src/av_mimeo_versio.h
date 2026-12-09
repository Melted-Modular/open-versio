#pragma once
#include <algorithm>
#include <array>
#include <cstdint>
#include "versio_inp.h"
#include "versio_out.h"
#include <numerus/color.h>

namespace versio {
template <uint32_t frame_count>
struct av_mimeo_versio {
    constexpr static uint32_t FRAME_COUNT=frame_count;
    constexpr static bool BLOCK=false;
    constexpr static numerus::color color0=numerus::color::black();
    constexpr static numerus::color color1=numerus::color::black();
    constexpr static numerus::color color2=numerus::color::black();
    constexpr static numerus::color color3=numerus::color::black();
    using stereo=std::array<float,2>;
    struct controls {
        float mix=.5f,repeats=.25f,zone=0.f,rate=.5f,halo=0.f,color=.5f,skew=.5f;
        int32_t playback=1,character=1; bool freeze=false;
        constexpr controls()=default;
        constexpr controls(const versio_inp& i):mix(i.k1),repeats(i.k2),zone(i.k3),rate(i.k4),halo(i.k5),color(i.k6),skew(i.k7),playback(i.sw1),character(i.sw2),freeze(i.btn_gate||i.jack_gate){}
    };
    using ctl_t=controls;
    static constexpr std::array<numerus::color,8> palette={{
        {232,75,60},{241,139,54},{230,212,72},{131,198,91},
        {40,189,160},{50,152,212},{104,107,216},{189,101,201}}};
    static constexpr std::array<float,8> lo={{.002f,.006f,.015f,.035f,.080f,.180f,.400f,.900f}};
    static constexpr std::array<float,8> hi={{.012f,.035f,.090f,.240f,.600f,1.500f,3.f,6.f}};
    stereo* buffer=nullptr; uint32_t size=0,write=0;
    float sr=96000.f,delay=24000.f,target=24000.f,feedback=0.f,mixv=.5f,colorv=.5f,halov=0.f,skewv=.5f;
    float lpL=0.f,lpR=0.f,apL1=0.f,apL2=0.f,apR1=0.f,apR2=0.f;
    bool reverse=false,alternate=false,alt_direction=false,freeze=false;
    uint32_t alt_count=0,alt_period=1;
    template<class A> void set_frame_rate(float fps,A* a){
        sr=fps; size=static_cast<uint32_t>(6.2f*fps)+8U;
        a->alloc_array_init(size,&buffer,"mimeo_versio_delay");
        delay=target=fps*.25f; alt_period=static_cast<uint32_t>(fps*.25f); clear_memory();
    }
    void clear_memory(){if(buffer)std::fill(buffer,buffer+size,stereo{});write=0;lpL=lpR=apL1=apL2=apR1=apR2=0;alt_count=0;alt_direction=false;}
    static constexpr float norm(float x){return x<0?0:(x>1?1:x);}
    static float clip(float x){return x/(1.f+(x<0?-x:x));}
    stereo read(float frames,bool rev,uint32_t skew) const {
        float p=static_cast<float>(write)+(rev?frames:-frames)-static_cast<float>(skew);
        while(p<0) p+=size;
        while(p>=size) p-=size;
        uint32_t a=static_cast<uint32_t>(p),b=rev?(a+size-1U)%size:(a+1U)%size;
        float f=p-static_cast<float>(a);
        return {buffer[a][0]+(buffer[b][0]-buffer[a][0])*f,buffer[a][1]+(buffer[b][1]-buffer[a][1])*f};
    }
    constexpr versio_out control(const controls& c){
        float z=norm(c.zone)*7.f; uint32_t zi=static_cast<uint32_t>(z),zn=zi<7?zi+1:7;
        float t=z-static_cast<float>(zi),r=norm(c.rate);
        target=std::clamp((lo[zi]+(hi[zi]-lo[zi])*r)*sr,2.f,static_cast<float>(size-3U));
        mixv=norm(c.mix);colorv=norm(c.color);halov=norm(c.halo);skewv=norm(c.skew);
        float ceiling=c.character==0?.78f:(c.character==1?.94f:1.08f);
        feedback=norm(c.repeats)*ceiling;
        reverse=c.playback==0;alternate=c.playback==2;freeze=c.freeze;
        auto led=numerus::color::blend(static_cast<uint8_t>(t * 255.0f),palette[zi],palette[zn]);
        return {led,led,led,led};
    }
    stereo operator()(stereo in){
        if(!buffer||size<8)return in;
        delay+=(target-delay)*.00035f; delay=std::clamp(delay,2.f,static_cast<float>(size-3U));
        bool rev=alternate?alt_direction:reverse;
        uint32_t skew=static_cast<uint32_t>(skewv*.012f*sr);
        stereo d=read(delay,rev,skew);
        float c=.012f+colorv*.78f;lpL+=(d[0]-lpL)*c;lpR+=(d[1]-lpR)*c;
        float a=.35f+halov*.26f;
        float l1=-a*lpL+apL1,l2=-a*l1+apL2,r1=-a*lpR+apR1,r2=-a*r1+apR2;
        apL1=lpL+a*l1;apL2=l1+a*l2;apR1=lpR+a*r1;apR2=r1+a*r2;
        float wetL=lpL*(1.f-halov*.62f)+l2*halov*.62f;
        float wetR=lpR*(1.f-halov*.62f)+r2*halov*.62f;
        float fb=freeze?1.f:feedback;if(fb>1.f)fb=1.f;
        float wl=(freeze?0.f:in[0])+wetL*fb,wr=(freeze?0.f:in[1])+wetR*fb;
        if(feedback>1.f){wl=clip(wl*2.f);wr=clip(wr*2.f);}
        else if(feedback>.78f){wl=clip(wl*1.35f);wr=clip(wr*1.35f);}
        buffer[write]={std::clamp(wl,-1.f,1.f),std::clamp(wr,-1.f,1.f)};
        stereo out={in[0]+(wetL-in[0])*mixv,in[1]+(wetR-in[1])*mixv};
        write=(write+1U)%size;
        if(alternate&&++alt_count>=alt_period){alt_count=0;alt_direction=!alt_direction;}
        return out;
    }
    constexpr void finish(){} constexpr void print(){}
};
}
