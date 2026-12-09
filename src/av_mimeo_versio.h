#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <new>
#include "versio_inp.h"
#include "versio_out.h"
#include <numerus/color.h>

// Mimeo Versio v4. Independent implementation of the public Mimeophon
// functional specification, not a copy of Make Noise's proprietary DSP.
namespace versio
{
template <uint32_t frame_count>
struct av_mimeo_versio
{
    static constexpr uint32_t FRAME_COUNT=frame_count;
    static constexpr bool BLOCK=false;
    static constexpr numerus::color color0=numerus::color::black();
    static constexpr numerus::color color1=numerus::color::black();
    static constexpr numerus::color color2=numerus::color::black();
    static constexpr numerus::color color3=numerus::color::black();
    using stereo=std::array<float,2>;
    using ctl_t=versio_inp;
    static constexpr std::array<numerus::color,8> zone_colors={{
        {232,75,60},{241,139,54},{230,212,72},{131,198,91},
        {40,189,160},{50,152,212},{104,107,216},{189,101,201}
    }};
    static constexpr std::array<float,8> lo={{
        .001275f,.0204f,.0816f,.1632f,.3264f,.6528f,1.3056f,2.6112f
    }};
    static constexpr std::array<float,8> hi={{
        .0204f,.0816f,.3264f,.6528f,1.3056f,2.6112f,5.2224f,41.7792f
    }};
    static constexpr std::array<float,13> beats={{
        2.f,1.75f,5.f/3.f,1.5f,4.f/3.f,1.25f,1.f,.8f,.75f,2.f/3.f,.6f,4.f/7.f,.5f
    }};
    static float unit(float x) {return std::clamp(x,0.f,1.f);}
    static float lerp(float a,float b,float t){return a+(b-a)*t;}
    // Nonexpansive soft knee: unity small-signal gain in all character modes.
    static float knee(float x,float k)
    {
        const float a=std::fabs(x);
        if(a<=k)return x;
        const float h=1.f-k,d=a-k,y=k+h*d/(h+d);
        return x<0.f?-y:y;
    }
    struct diffuser
    {
        std::array<float,1024> mem{};
        uint32_t pos=0;
        float tick(float x,uint32_t n)
        {
            constexpr float g=.55f;
            const float z=mem[pos],y=z-g*x;
            mem[pos]=x+g*y;
            if(++pos>=n)pos=0;
            return y;
        }
    };
    // Two input diffusers per channel, four mutually coupled, damped delay
    // lines. Orthogonal feedback matrix, gain strictly below unity.
    struct halo_network
    {
        std::array<diffuser,4> ap{};
        std::array<std::array<float,4096>,4> lines{};
        std::array<uint32_t,4> pos{};
        std::array<float,4> lp{};
        static constexpr std::array<uint32_t,4> lengths={{1493,2081,2957,3911}};
        stereo tick(stereo x,float a)
        {
            const float l=ap[1].tick(ap[0].tick(x[0],293),701);
            const float r=ap[3].tick(ap[2].tick(x[1],419),983);
            const std::array<float,4> injection={{.35f*l,.35f*r,-.35f*r,.35f*l}};
            std::array<float,4> v{};
            float sum=0.f;
            const float damp=.20f-.10f*a,gain=.55f+.37f*a;
            for(uint32_t i=0;i<4;i++)
            {
                v[i]=lines[i][pos[i]];
                lp[i]+=damp*(v[i]-lp[i]);
                sum+=lp[i];
            }
            for(uint32_t i=0;i<4;i++)
            {
                lines[i][pos[i]]=injection[i]+gain*(lp[i]-.5f*sum);
                if(++pos[i]>=lengths[i])pos[i]=0;
            }
            return {{.5f*(v[0]+v[1]-v[2]+v[3]),.5f*(v[0]-v[1]+v[2]+v[3])}};
        }
        void clear()
        {
            for(auto& d:ap){d.mem.fill(0.f);d.pos=0;}
            for(auto& l:lines)l.fill(0.f);
            pos.fill(0);lp.fill(0.f);
        }
    };
    halo_network* halo=nullptr;
    stereo* history=nullptr;
    uint32_t size=0,write=0,valid=0;
    float sr=96000.f,maxdelay=1.f,alpha=0.f,fade_step=0.f;
    volatile bool clear_requested=false;
    struct reader
    {
        stereo d{{128.f,128.f}},goal{{128.f,128.f}},phase{{0.f,0.f}};
        int zone=-1;
        bool reverse=false,sync=false;
    };
    reader current{},next{};
    bool initialized=false,fading=false,alternating=false,alternate_reverse=false;
    int previous_playback=-1,zone=0;
    float fade=0.f,alternate_left=0.f;
    float mix_t=.5f,rep_t=0.f,halo_t=0.f,knee_t=.94f;
    float mix_v=.5f,rep_v=0.f,halo_v=0.f,knee_v=.94f;
    float lpcoef_t=.5f,lpcoef=.5f;
    stereo low{{0.f,0.f}},dc{{0.f,0.f}},prev{{0.f,0.f}};
    template<class alloc_t>
    void set_frame_rate(float fps,alloc_t* alloc)
    {
        sr=fps;
        // A single shared 43s stereo history exposes old sound in every zone.
        // 33.0 MB at 96kHz, within the board's documented 64 MiB SDRAM.
        size=static_cast<uint32_t>(43.f*sr)+16;
        alloc->alloc_array_init(size,&history,"mimeo_nested_history");
        alloc->alloc(&halo,"mimeo_halo_fdn");
        ::new (static_cast<void*>(halo)) halo_network;
        maxdelay=static_cast<float>(size-4);
        alpha=1.f/(.012f*sr);
        fade_step=1.f/(.012f*sr);
        clear_requested=true;
    }
    void clear_memory(){clear_requested=true;}
    void reset()
    {
        write=valid=0;
        low.fill(0.f);dc.fill(0.f);prev.fill(0.f);
        if(halo)halo->clear();
        initialized=fading=false;fade=0.f;
        alternate_left=0.f;alternate_reverse=false;
    }
    float tap(float delay,uint32_t ch) const
    {
        delay=std::clamp(delay,4.f,maxdelay);
        const uint32_t whole=static_cast<uint32_t>(delay);
        // Until enough audio has been recorded, avoid revealing stale memory.
        if(whole+1>valid)return 0.f;
        const uint32_t a=write>=whole?write-whole:size-(whole-write);
        const uint32_t b=a==0?size-1:a-1;
        return lerp(history[a][ch],history[b][ch],delay-static_cast<float>(whole));
    }
    float read(reader& h,uint32_t ch)
    {
        const float delta=h.goal[ch]-h.d[ch];
        h.d[ch]+=std::clamp(delta*.002f,-.65f,.65f);
        const float d=h.d[ch];
        if(!h.reverse)return tap(d,ch);
        // Overlapping triangular-window reverse grains. Delay increases at
        // two samples per sample, so the actual read pointer moves backwards.
        const float g=std::min(std::min(d*.5f,sr*.30f),std::min(d-4.f,maxdelay-d));
        if(g<8.f)return tap(d,ch);
        float p=h.phase[ch],q=p+.5f;
        if(q>=1.f)q-=1.f;
        const float w=1.f-std::fabs(2.f*p-1.f);
        const float y=lerp(tap(d-g+2.f*g*q,ch),tap(d-g+2.f*g*p,ch),w);
        p+=1.f/g;if(p>=1.f)p-=1.f;
        h.phase[ch]=p;
        return y;
    }
    float free_delay(int z,float rate) const
    {
        return sr*hi[z]*std::exp2(-unit(rate)*((z==0||z==7)?4.f:2.f));
    }
    float clock_delay(int z,float rate,float period) const
    {
        // tempo_fps already contains frames, NOT seconds.
        // Anchor the clock in the closest free-running zone.
        const float sec=period/sr;
        int anchor=0;
        float best=100.f;
        for(int i=0;i<8;i++)
        {
            const float e=std::fabs(std::log2(sec/std::sqrt(lo[i]*hi[i])));
            if(e<best){best=e;anchor=i;}
        }
        static constexpr std::array<int,8> octave={{0,2,4,5,6,7,8,9}};
        const int idx=std::clamp(static_cast<int>(unit(rate)*12.f+.5f),0,12);
        float d=period*beats[idx]*std::exp2(static_cast<float>(octave[z]-octave[anchor]));
        while(d>maxdelay)d*=.5f;
        return std::clamp(d,4.f,maxdelay);
    }
    versio_out control(const versio_inp& ctl)
    {
        if(clear_requested){clear_requested=false;reset();}
        const float zpos=unit(ctl.k3)*8.f;
        const int candidate=std::min(7,static_cast<int>(zpos));
        if(!initialized || (candidate>zone && zpos>float(zone+1)+.035f)
                        || (candidate<zone && zpos<float(zone)-.035f))zone=candidate;
        mix_t=unit(ctl.k1);rep_t=unit(ctl.k2);halo_t=unit(ctl.k5);
        knee_t=ctl.sw2==0?.94f:(ctl.sw2==1?.72f:.48f);
        const float fc=180.f*std::exp2(unit(ctl.k6)*7.55f);
        lpcoef_t=1.f-std::exp(-6.2831853f*fc/sr);
        const float rate=unit(ctl.k4),skew=(unit(ctl.k7)-.5f)*.60f;
        const bool sync=ctl.tempo_fps>0;
        const bool alt=ctl.sw1==2;
        if(ctl.sw1!=previous_playback)
        {
            alternate_reverse=false;alternate_left=0.f;
            previous_playback=ctl.sw1;
        }
        alternating=alt;
        reader target{};
        target.zone=zone;target.sync=sync;
        target.reverse=alt?alternate_reverse:ctl.sw1==0;
        for(uint32_t c=0;c<2;c++)
        {
            const float r=unit(rate+(c==0?skew:-skew));
            const float d=sync?clock_delay(zone,r,float(ctl.tempo_fps)):free_delay(zone,r);
            target.d[c]=target.goal[c]=std::clamp(d,4.f,maxdelay);
        }
        if(!initialized){current=target;initialized=true;}
        // Never restart an active crossfade on every control block.
        // After completion, immediately adopt the latest requested destination.
        if(!fading)
        {
            bool jump=current.zone!=target.zone||current.reverse!=target.reverse||current.sync!=target.sync;
            for(uint32_t c=0;c<2;c++)
            {
                const float delta=std::fabs(target.d[c]-current.d[c]);
                if(sync && delta>std::max(3.f,current.d[c]*.002f))jump=true;
                if(!sync && delta>std::max(sr*.012f,current.d[c]*.12f))jump=true;
            }
            if(jump){next=target;fade=0.f;fading=true;}
            else if(!sync)current.goal=target.goal;
        }
        if(alternating&&alternate_left<=0.f)
            alternate_left=std::max(sr*.025f,.5f*(target.d[0]+target.d[1]));
        const auto led=zone_colors[zone];
        return {led,led,led,led};
    }
    stereo operator()(stereo in)
    {
        if(!initialized||!history||!halo)return in;
        mix_v+=alpha*(mix_t-mix_v);
        rep_v+=alpha*(rep_t-rep_v);
        halo_v+=alpha*(halo_t-halo_v);
        knee_v+=alpha*(knee_t-knee_v);
        lpcoef+=alpha*(lpcoef_t-lpcoef);
        stereo wet{};
        for(uint32_t c=0;c<2;c++)
        {
            const float a=read(current,c);
            wet[c]=fading?lerp(a,read(next,c),fade):a;
        }
        if(fading)
        {
            fade+=fade_step;
            if(fade>=1.f){current=next;fading=false;fade=0.f;}
        }
        // Cumulative COLOR; the loop is stable in all switch positions.
        // REPEATS at minimum is a single echo, at maximum near-infinite.
        const float fb=.997f*rep_v*(2.f-rep_v);
        stereo colored{};
        for(uint32_t c=0;c<2;c++)
        {
            low[c]+=lpcoef*(wet[c]-low[c]);
            const float hp=low[c]-prev[c]+.9993f*dc[c];
            prev[c]=low[c];dc[c]=hp;
            colored[c]=hp;
            history[write][c]=knee(in[c]+fb*hp,knee_v);
        }
        if(++write==size)write=0;
        if(valid<size)++valid;
        // HALO is driven by the echoes rather than the dry input, with its
        // own bounded decay; it cannot destabilize the main feedback loop.
        const stereo diffuse=halo->tick(colored,halo_v);
        const float amount=.78f*halo_v;
        stereo out{};
        for(uint32_t c=0;c<2;c++)
        {
            const float effected=lerp(colored[c],knee(diffuse[c],.88f),amount);
            out[c]=std::clamp(lerp(in[c],effected,mix_v),-.99999f,.99999f);
        }
        if(alternating)
        {
            alternate_left-=1.f;
            if(alternate_left<=0.f)alternate_reverse=!alternate_reverse;
        }
        return out;
    }
    constexpr void finish(){}
    constexpr void print(){}
};
}
