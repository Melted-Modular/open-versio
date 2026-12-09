#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include "versio_inp.h"
#include "versio_out.h"
#include <numerus/color.h>

namespace versio
{
template <uint32_t frame_count>
struct av_mimeo_versio
{
    constexpr static uint32_t FRAME_COUNT = frame_count;
    constexpr static bool BLOCK = false;
    constexpr static numerus::color color0 = numerus::color::black();
    constexpr static numerus::color color1 = numerus::color::black();
    constexpr static numerus::color color2 = numerus::color::black();
    constexpr static numerus::color color3 = numerus::color::black();
    using stereo = std::array<float, 2>;

    struct controls
    {
        float mix = 0.5f, repeats = 0.25f, zone = 0.0f, rate = 0.5f;
        float halo = 0.0f, color = 0.5f, skew = 0.5f;
        int32_t playback = 1, character = 1, tempo_fps = 0;
        bool freeze_gate = false;
        constexpr controls() = default;
        constexpr controls(const versio_inp& in)
            : mix(in.k1), repeats(in.k2), zone(in.k3), rate(in.k4),
              halo(in.k5), color(in.k6), skew(in.k7), playback(in.sw1),
              character(in.sw2), tempo_fps(in.tempo_fps), freeze_gate(in.jack_gate) {}
    };
    using ctl_t = controls;

    static constexpr std::array<numerus::color, 8> zone_colors = {{
        {232,75,60},{241,139,54},{230,212,72},{131,198,91},
        {40,189,160},{50,152,212},{104,107,216},{189,101,201}
    }};
    static constexpr std::array<float, 8> zone_min_seconds = {{
        .002f,.006f,.015f,.035f,.080f,.180f,.400f,.900f
    }};
    static constexpr std::array<float, 8> zone_max_seconds = {{
        .012f,.035f,.090f,.240f,.600f,1.500f,3.000f,6.000f
    }};

    struct diffuser
    {
        static constexpr std::array<uint32_t,4> lengths = {{149U,211U,239U,251U}};
        std::array<std::array<float,256>,4> memory{};
        std::array<uint32_t,4> index{};
        float process(float x, float amount)
        {
            const float g = .25f + amount * .55f;
            for(uint32_t s=0;s<4U;++s)
            {
                const uint32_t i=index[s];
                const float y=memory[s][i]-g*x;
                memory[s][i]=x+g*y;
                index[s]=(i+1U==lengths[s])?0U:i+1U;
                x=y;
            }
            return x;
        }
        void clear()
        {
            for(auto& line:memory) line.fill(0.0f);
            index.fill(0U);
        }
    };

    stereo* buffer=nullptr;
    uint32_t size=0U, write=0U;
    float sample_rate=96000.0f, read_pos=0.0f;
    float base_delay=24000.0f, target_delay=24000.0f, pending_retarget=0.0f;
    float rate_ratio=1.0f, feedback=0.0f, drive_value=1.0f;
    float mix_value=.5f, color_value=.5f, halo_value=0.0f, skew_value=.5f;
    float lp_l=0.0f, lp_r=0.0f, alternate_countdown=0.0f;
    bool reverse_state=false, alternate_state=false, alternate_reverse=false;
    bool freeze_state=false, head_ready=false;
    diffuser diffuse_l{}, diffuse_r{};

    template<class alloc_t>
    void set_frame_rate(float fps, alloc_t* alloc)
    {
        sample_rate=fps;
        size=static_cast<uint32_t>(6.2f*fps)+8U;
        alloc->alloc_array_init(size,&buffer,"mimeo_versio_delay");
        base_delay=target_delay=fps*.25f;
        clear_memory();
    }

    static constexpr float clamp01(float x)
    { return x<0.0f?0.0f:(x>1.0f?1.0f:x); }

    static float wrap_position(float p,float length)
    {
        while(p<0.0f) p+=length;
        while(p>=length) p-=length;
        return p;
    }

    static float soft_clip(float x,float drive)
    {
        const float v=x*drive, v2=v*v;
        return std::clamp(v*(27.0f+v2)/(27.0f+9.0f*v2),-1.0f,1.0f);
    }

    float read_channel(float position,uint32_t channel,bool reverse) const
    {
        const float p=wrap_position(position,static_cast<float>(size));
        const uint32_t a=static_cast<uint32_t>(p);
        const uint32_t b=reverse?((a==0U)?size-1U:a-1U):((a+1U==size)?0U:a+1U);
        const float f=p-static_cast<float>(a);
        return buffer[a][channel]+(buffer[b][channel]-buffer[a][channel])*f;
    }

    void clear_memory()
    {
        if(buffer!=nullptr) std::fill(buffer,buffer+size,stereo{});
        write=0U; read_pos=0.0f; head_ready=false;
        lp_l=lp_r=0.0f;
        diffuse_l.clear(); diffuse_r.clear();
        alternate_countdown=0.0f; alternate_reverse=false; pending_retarget=0.0f;
    }

    constexpr versio_out control(const controls& ctl)
    {
        const float zpos=clamp01(ctl.zone)*7.0f;
        const uint32_t zone=static_cast<uint32_t>(zpos);
        const uint32_t next=(zone<7U)?zone+1U:7U;
        const float zf=zpos-static_cast<float>(zone);
        const float zmin=zone_min_seconds[zone]+(zone_min_seconds[next]-zone_min_seconds[zone])*zf;
        const float zmax=zone_max_seconds[zone]+(zone_max_seconds[next]-zone_max_seconds[zone])*zf;
        const float c0=.5f*(zone_min_seconds[zone]+zone_max_seconds[zone]);
        const float c1=.5f*(zone_min_seconds[next]+zone_max_seconds[next]);
        target_delay=(c0+(c1-c0)*zf)*sample_rate;
        if(ctl.tempo_fps>0)
            target_delay=std::clamp(static_cast<float>(ctl.tempo_fps),zmin*sample_rate,zmax*sample_rate);
        if(head_ready)
        {
            pending_retarget+=target_delay-base_delay;
            base_delay=target_delay;
        }

        mix_value=clamp01(ctl.mix);
        color_value=clamp01(ctl.color);
        halo_value=clamp01(ctl.halo);
        skew_value=clamp01(ctl.skew);
        rate_ratio=std::clamp(std::exp2((clamp01(ctl.rate)-.5f)*2.0f),.25f,4.0f);

        const float repeat=clamp01(ctl.repeats);
        if(ctl.character==0) { feedback=repeat*.78f; drive_value=1.0f; }
        else if(ctl.character==1) { feedback=repeat*.94f; drive_value=1.8f; }
        else { feedback=repeat*1.08f; drive_value=3.2f; }

        reverse_state=ctl.playback==0;
        alternate_state=ctl.playback==2;
        freeze_state=ctl.freeze_gate;

        if(!head_ready && size>8U)
        {
            const float d=std::clamp(target_delay,2.0f,static_cast<float>(size-4U));
            read_pos=wrap_position(static_cast<float>(write)-d,static_cast<float>(size));
            base_delay=d;
            head_ready=true;
        }

        const numerus::color led=numerus::color::blend(
            static_cast<uint8_t>(zf*255.0f),zone_colors[zone],zone_colors[next]);
        return {led,led,led,led};
    }

    stereo operator()(stereo in)
    {
        if(buffer==nullptr || size<8U) return in;
        const float max_delay=static_cast<float>(size-4U), min_delay=2.0f;
        const float skew=(skew_value-.5f)*.024f*sample_rate;
        const bool reverse=alternate_state?alternate_reverse:reverse_state;

        if(!head_ready)
        {
            read_pos=wrap_position(static_cast<float>(write)-std::clamp(target_delay,min_delay,max_delay),static_cast<float>(size));
            base_delay=target_delay; head_ready=true;
        }
        if(pending_retarget!=0.0f)
        {
            const float step=pending_retarget*.0005f;
            read_pos=wrap_position(read_pos-step,static_cast<float>(size));
            pending_retarget-=step;
            if(std::fabs(pending_retarget)<.01f) pending_retarget=0.0f;
        }

        const float dl=read_channel(read_pos-skew*.5f,0U,reverse);
        const float dr=read_channel(read_pos+skew*.5f,1U,reverse);
        const float cutoff=.015f+color_value*.92f;
        lp_l+=(dl-lp_l)*cutoff;
        lp_r+=(dr-lp_r)*cutoff;
        const float halo_l=diffuse_l.process(lp_l,halo_value);
        const float halo_r=diffuse_r.process(lp_r,halo_value);
        const float wet_l=lp_l*(1.0f-halo_value)+halo_l*halo_value;
        const float wet_r=lp_r*(1.0f-halo_value)+halo_r*halo_value;
        const float cross=halo_value*.22f;
        const float fb_l=(wet_l*(1.0f-cross)+wet_r*cross);
        const float fb_r=(wet_r*(1.0f-cross)+wet_l*cross);
        const float fb=freeze_state?.9995f:std::min(feedback,1.0f);
        float wl=(freeze_state?0.0f:in[0])+fb_l*fb;
        float wr=(freeze_state?0.0f:in[1])+fb_r*fb;
        if(!freeze_state && feedback>.78f)
        {
            wl=soft_clip(wl,drive_value);
            wr=soft_clip(wr,drive_value);
        }
        buffer[write]={std::clamp(wl,-1.0f,1.0f),std::clamp(wr,-1.0f,1.0f)};
        const stereo out={{in[0]+(wet_l-in[0])*mix_value,in[1]+(wet_r-in[1])*mix_value}};

        write=(write+1U==size)?0U:write+1U;
        read_pos=wrap_position(read_pos+(reverse?-rate_ratio:rate_ratio),static_cast<float>(size));
        const float distance=wrap_position(static_cast<float>(write)-read_pos,static_cast<float>(size));
        if(distance<min_delay || distance>max_delay)
        {
            read_pos=wrap_position(static_cast<float>(write)-std::clamp(target_delay,min_delay,max_delay),static_cast<float>(size));
        }

        if(alternate_state)
        {
            alternate_countdown-=1.0f;
            if(alternate_countdown<=0.0f)
            {
                alternate_reverse=!alternate_reverse;
                alternate_countdown=std::max(target_delay,sample_rate*.08f);
                read_pos=wrap_position(static_cast<float>(write)-std::clamp(target_delay,min_delay,max_delay),static_cast<float>(size));
            }
        }
        else
        {
            alternate_reverse=false;
            alternate_countdown=std::max(target_delay,sample_rate*.08f);
        }
        return out;
    }

    constexpr void finish() {}
    constexpr void print() {}
};
}
