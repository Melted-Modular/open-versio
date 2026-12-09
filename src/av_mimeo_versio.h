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
        float mix=.5f, repeats=.25f, zone=0.0f, rate=.5f;
        float halo=0.0f, color=.5f, skew=.5f;
        int32_t playback=1, character=1, tempo_fps=0;
        bool freeze_gate=false;
        constexpr controls() = default;
        constexpr controls(const versio_inp& in)
            : mix(in.k1), repeats(in.k2), zone(in.k3), rate(in.k4),
              halo(in.k5), color(in.k6), skew(in.k7), playback(in.sw1),
              character(in.sw2), tempo_fps(in.tempo_fps), freeze_gate(in.jack_gate) {}
    };
    using ctl_t=controls;

    static constexpr std::array<numerus::color,8> zone_colors={{
        {232,75,60},{241,139,54},{230,212,72},{131,198,91},
        {40,189,160},{50,152,212},{104,107,216},{189,101,201}
    }};
    static constexpr std::array<float,8> zone_seconds={{
        .007f,.021f,.053f,.138f,.340f,.840f,1.700f,3.450f
    }};
    // Tap-tempo multipliers: short zones divide the beat; long zones extend it.
    static constexpr std::array<float,8> tempo_ratios={{
        .125f,.25f,.5f,1.0f,1.5f,2.0f,3.0f,4.0f
    }};

    // Four parallel feedback combs followed by two all-pass stages per side.
    // These are deliberately much longer than the previous tiny diffuser taps.
    struct reverb_channel
    {
        static constexpr uint32_t comb_size=2048U;
        static constexpr uint32_t ap_size=512U;
        std::array<std::array<float,comb_size>,4> comb{};
        std::array<std::array<float,ap_size>,2> allpass{};
        std::array<uint32_t,4> ci{};
        std::array<uint32_t,2> ai{};
        static constexpr std::array<uint32_t,4> comb_len={{1301U,1423U,1559U,1789U}};
        static constexpr std::array<uint32_t,2> ap_len={{331U,479U}};
        float process(float x,float amount)
        {
            const float fb=.48f+amount*.24f;
            float sum=0.0f;
            for(uint32_t n=0;n<4U;++n)
            {
                const float y=comb[n][ci[n]];
                comb[n][ci[n]]=x+y*fb;
                ci[n]=(ci[n]+1U==comb_len[n])?0U:ci[n]+1U;
                sum+=y*.25f;
            }
            float y=sum;
            const float g=.32f+amount*.10f;
            for(uint32_t n=0;n<2U;++n)
            {
                const float z=allpass[n][ai[n]];
                const float v=y+z*g;
                allpass[n][ai[n]]=y-z*g;
                ai[n]=(ai[n]+1U==ap_len[n])?0U:ai[n]+1U;
                y=z-g*v;
            }
            return y;
        }
        void clear()
        {
            for(auto& a:comb) a.fill(0.0f);
            for(auto& a:allpass) a.fill(0.0f);
            ci.fill(0U); ai.fill(0U);
        }
    };

    stereo* buffer=nullptr;
    uint32_t size=0U,write=0U;
    float sample_rate=96000.0f;
    float delay_samples=24000.0f,old_delay=24000.0f,target_delay=24000.0f;
    float zone_fade=1.0f,rate_phase=0.0f,rate_ratio=1.0f;
    float mix_value=.5f,repeats_value=.25f,feedback=.35f;
    float color_value=.5f,halo_value=0.0f,skew_value=.5f;
    float mix_target=.5f,repeats_target=.25f,color_target=.5f;
    float halo_target=0.0f,skew_target=.5f,rate_target=1.0f;
    float tone_l=0.0f,tone_r=0.0f;
    float drive_value=1.0f;
    int32_t character_state=1;
    bool reverse_state=false,alternate_state=false,alternate_reverse=false;
    bool freeze_state=false;
    float alternate_countdown=0.0f;
    reverb_channel verb_l{},verb_r{};

    template<class alloc_t>
    void set_frame_rate(float fps,alloc_t* alloc)
    {
        sample_rate=fps;
        size=static_cast<uint32_t>(6.2f*fps)+8U;
        alloc->alloc_array_init(size,&buffer,"mimeo_versio_delay");
        delay_samples=old_delay=target_delay=fps*.25f;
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
        const float v=x*drive,v2=v*v;
        return std::clamp(v*(27.0f+v2)/(27.0f+9.0f*v2),-1.0f,1.0f);
    }

    float read_delay(float delay,uint32_t channel,bool reverse) const
    {
        const float p=wrap_position(static_cast<float>(write)-delay,static_cast<float>(size));
        const uint32_t a=static_cast<uint32_t>(p);
        const uint32_t b=reverse?((a==0U)?size-1U:a-1U):((a+1U==size)?0U:a+1U);
        const float f=p-static_cast<float>(a);
        return buffer[a][channel]+(buffer[b][channel]-buffer[a][channel])*f;
    }

    void clear_memory()
    {
        if(buffer!=nullptr) std::fill(buffer,buffer+size,stereo{});
        write=0U; rate_phase=0.0f; zone_fade=1.0f;
        tone_l=tone_r=0.0f; alternate_countdown=0.0f;
        alternate_reverse=false; verb_l.clear(); verb_r.clear();
    }

    constexpr versio_out control(const controls& ctl)
    {
        const float zp=clamp01(ctl.zone)*7.0f;
        const uint32_t zi=static_cast<uint32_t>(zp);
        const uint32_t zn=zi<7U?zi+1U:7U;
        const uint32_t led_zone=static_cast<uint32_t>(std::min(7.0f,zp+.5f));
        float new_delay=zone_seconds[zi]+(zone_seconds[zn]-zone_seconds[zi])*(zp-static_cast<float>(zi));
        if(ctl.tempo_fps>0)
        {
            // tempo_fps is the tapped beat period in audio frames. ZONE selects
            // a musical division/multiple, rather than clamping the beat to a
            // narrow time window that made tap tempo appear ineffective.
            new_delay=static_cast<float>(ctl.tempo_fps)*tempo_ratios[led_zone];
        }
        new_delay=std::clamp(new_delay*sample_rate,2.0f,static_cast<float>(size-4U));
        if(std::fabs(new_delay-target_delay)>1.0f)
        {
            old_delay=delay_samples;
            target_delay=new_delay;
            zone_fade=0.0f;
            rate_phase=0.0f;
        }

        mix_target=clamp01(ctl.mix);
        repeats_target=clamp01(ctl.repeats);
        color_target=clamp01(ctl.color);
        halo_target=clamp01(ctl.halo);
        skew_target=clamp01(ctl.skew);
        // Left is slower, centre is nominal, right is faster.
        rate_target=std::exp2((.5f-clamp01(ctl.rate))*.65f);

        character_state=ctl.character<0?0:(ctl.character>2?2:static_cast<int32_t>(ctl.character));
        if(character_state==0) { feedback=.08f+repeats_target*.62f; drive_value=1.0f; }
        else if(character_state==1) { feedback=.10f+repeats_target*.66f; drive_value=1.25f; }
        else { feedback=.12f+repeats_target*.70f; drive_value=1.8f; }

        reverse_state=ctl.playback==0;
        alternate_state=ctl.playback==2;
        freeze_state=ctl.freeze_gate;
        if(alternate_state && alternate_countdown<=0.0f)
            alternate_countdown=std::max(target_delay,sample_rate*.12f);

        const numerus::color led=zone_colors[led_zone];
        return {led,led,led,led};
    }

    stereo operator()(stereo in)
    {
        if(buffer==nullptr || size<8U) return in;
        const float max_delay=static_cast<float>(size-4U);
        // Smooth continuous controls over a few milliseconds to avoid zipper
        // noise and transient overloads while keeping the panel responsive.
        const float smooth=std::min(1.0f,1.0f/(sample_rate*.006f));
        mix_value+=(mix_target-mix_value)*smooth;
        repeats_value+=(repeats_target-repeats_value)*smooth;
        color_value+=(color_target-color_value)*smooth;
        halo_value+=(halo_target-halo_value)*smooth;
        skew_value+=(skew_target-skew_value)*smooth;
        rate_ratio+=(rate_target-rate_ratio)*smooth;
        const float skew=(skew_value-.5f)*.012f*sample_rate;
        const bool reverse=alternate_state?alternate_reverse:reverse_state;

        if(zone_fade<1.0f)
            zone_fade=std::min(1.0f,zone_fade+1.0f/(sample_rate*.035f));
        delay_samples=target_delay;
        const float rate_offset=rate_phase;
        const float d_new=std::clamp(target_delay+rate_offset,2.0f,max_delay);
        const float d_old=std::clamp(old_delay+rate_offset,2.0f,max_delay);

        const float l0=read_delay(d_old+skew*.5f,0U,reverse);
        const float r0=read_delay(d_old-skew*.5f,1U,reverse);
        const float l1=read_delay(d_new+skew*.5f,0U,reverse);
        const float r1=read_delay(d_new-skew*.5f,1U,reverse);
        const float wet_l=l0+(l1-l0)*zone_fade;
        const float wet_r=r0+(r1-r0)*zone_fade;

        const float cutoff=.025f+color_value*.90f;
        tone_l+=(wet_l-tone_l)*cutoff;
        tone_r+=(wet_r-tone_r)*cutoff;
        const float rv_l=verb_l.process(tone_l,halo_value);
        const float rv_r=verb_r.process(tone_r,halo_value);
        const float diffuse_mix=halo_value;
        const float shaped_l=tone_l*(1.0f-diffuse_mix)+rv_l*diffuse_mix;
        const float shaped_r=tone_r*(1.0f-diffuse_mix)+rv_r*diffuse_mix;
        const float cross=halo_value*.18f;
        const float fb_l=shaped_l*(1.0f-cross)+shaped_r*cross;
        const float fb_r=shaped_r*(1.0f-cross)+shaped_l*cross;

        const float fb=freeze_state?.9997f:feedback;
        float wl=(freeze_state?0.0f:in[0])+fb_l*fb;
        float wr=(freeze_state?0.0f:in[1])+fb_r*fb;
        if(character_state==1)
        {
            wl=soft_clip(wl,drive_value);
            wr=soft_clip(wr,drive_value);
        }
        else if(character_state==2)
        {
            wl=soft_clip(wl,drive_value);
            wr=soft_clip(wr,drive_value);
            wl=std::tanh(wl*1.7f);
            wr=std::tanh(wr*1.7f);
        }
        buffer[write]={std::clamp(wl,-1.0f,1.0f),std::clamp(wr,-1.0f,1.0f)};
        const stereo out={{in[0]+(shaped_l-in[0])*mix_value,
                           in[1]+(shaped_r-in[1])*mix_value}};

        write=(write+1U==size)?0U:write+1U;
        rate_phase+=rate_ratio-1.0f;
        const float phase_limit=std::max(2.0f,target_delay*.45f);
        rate_phase=std::clamp(rate_phase,-phase_limit,phase_limit);

        if(alternate_state)
        {
            alternate_countdown-=1.0f;
            if(alternate_countdown<=0.0f)
            {
                alternate_reverse=!alternate_reverse;
                alternate_countdown=std::max(target_delay,sample_rate*.12f);
                rate_phase=0.0f;
            }
        }
        else
        {
            alternate_reverse=false;
            alternate_countdown=std::max(target_delay,sample_rate*.12f);
        }
        return out;
    }

    constexpr void finish() {}
    constexpr void print() {}
};
}
