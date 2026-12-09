#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <new>
#include "versio_inp.h"
#include "versio_out.h"
#include <numerus/color.h>

// Mimeo Versio v10. Independent implementation of the public Mimeophon
// functional specification, not a copy of Make Noise's proprietary DSP.
namespace versio
{
template <uint32_t frame_count>
struct av_mimeo_versio
{
    static constexpr uint32_t FRAME_COUNT=frame_count;
    static constexpr bool BLOCK=false;
    static constexpr bool CUSTOM_BOOT_LEDS=true;
    static constexpr bool CUSTOM_FREEZE_TAP=true;
    static constexpr numerus::color color0=numerus::color::black();
    static constexpr numerus::color color1=numerus::color::black();
    static constexpr numerus::color color2=numerus::color::black();
    static constexpr numerus::color color3=numerus::color::black();
    using stereo=std::array<float,2>;
    using ctl_t=versio_inp;
    static constexpr std::array<numerus::color,8> zone_colors={{
        {255,0,0},{255,78,0},{255,220,0},{0,255,12},
        {0,255,180},{0,85,255},{75,0,255},{225,0,255}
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
    // V5 HALO: dense stereo diffusion with a slowly decorrelating tail.
    // The tank runs at 48 kHz, while the original delay remains at 96 kHz.
    struct diffuser
    {
        std::array<float,1024> mem{};
        uint32_t pos=0,valid=0;
        float tick(float x,uint32_t n)
        {
            constexpr float g=.63f;
            const float z=valid>=n?mem[pos]:0.f;
            const float y=z-g*x;
            mem[pos]=x+g*y;
            if(++pos>=n)pos=0;
            if(valid<n)++valid;
            return y;
        }
        void clear(){pos=valid=0;}
    };
    // Two overlapping, complementary windows read the history at 2x speed.
    // Pitch shifting is restricted to the wet reverb path, never the main delay.
    struct octave_shifter
    {
        static constexpr uint32_t capacity=4096,mask=capacity-1;
        std::array<stereo,capacity> mem{};
        uint32_t pos=0,valid=0,phase=0;
        stereo lp{},outlp{};
        stereo tick(stereo x)
        {
            constexpr uint32_t window=2048;
            const uint32_t p=phase,q=(p+window/2)%window;
            const float w=1.f-std::fabs(2.f*float(p)/float(window)-1.f);
            const uint32_t da=32+window-p,db=32+window-q;
            const uint32_t ia=(pos+capacity-da)&mask,ib=(pos+capacity-db)&mask;
            stereo y{};
            for(uint32_t c=0;c<2;c++)
            {
                lp[c]+=.24f*(x[c]-lp[c]);
                mem[pos][c]=lp[c];
                const float v=valid>window+32?lerp(mem[ib][c],mem[ia][c],w):0.f;
                outlp[c]+=.32f*(v-outlp[c]);
                y[c]=outlp[c];
            }
            pos=(pos+1)&mask;
            if(valid<capacity)++valid;
            phase=(phase+1)%window;
            return y;
        }
        void clear(){pos=valid=phase=0;lp.fill(0.f);outlp.fill(0.f);}
    };
    struct halo_network
    {
        static constexpr uint32_t capacity=5120;
        std::array<diffuser,8> ap{};
        std::array<diffuser,8> cloud_ap{};
        octave_shifter octave{};
        std::array<std::array<float,capacity>,8> lines{};
        std::array<float,8> lp{},phase{};
        uint32_t pos=0,valid=0;
        bool half=false;
        stereo input_prev{},out_prev{},out_next{},smear_prev{},smear_next{},smear{};
        stereo presence_prev{},presence_next{},presence{};
        stereo cloud_prev{},cloud_next{},cloud{},cloud_lp{};
        static constexpr std::array<uint32_t,8> lengths={{1709,2039,2381,2683,3121,3557,4001,4783}};
        static constexpr std::array<float,8> speeds={{.0000031f,.0000043f,.0000057f,.0000071f,.0000047f,.0000061f,.0000037f,.0000083f}};
        static constexpr std::array<float,8> depths={{7.f,13.f,9.f,17.f,11.f,19.f,14.f,21.f}};
        static constexpr float norm=.35355339059f;
        void tank(stereo x,float a,float color)
        {
            const float l=ap[3].tick(ap[2].tick(ap[1].tick(ap[0].tick(x[0],113),197),347),601);
            const float r=ap[7].tick(ap[6].tick(ap[5].tick(ap[4].tick(x[1],137),239),401),683);
            smear_next={{.86f*l+.14f*r,.86f*r+.14f*l}};
            std::array<float,8> v{};
            // Slow, sub-millisecond decorrelation prevents stationary ringing.
            // Fixed delay lengths and no pitch modulation of the main echoes.
            const float morph=unit((a-.42f)/.58f);
            const float dissolve=morph*morph*(3.f-2.f*morph);
            const float damp=lerp(.08f+.42f*color,.20f+.26f*color,dissolve);
            const float sh=unit((a-.30f)/.70f);
            const float harmonic=sh*sh*(3.f-2.f*sh);
            // Keep the combined regenerative paths conservative as shimmer rises.
            const float decay=lerp(.60f+.375f*a-.035f*harmonic,.975f,dissolve);
            const stereo pitched=octave.tick({{
                .63f*l+lerp(.20f,.025f,dissolve)*knee(out_next[0],.78f),
                .63f*r+lerp(.20f,.025f,dissolve)*knee(out_next[1],.78f)
            }});
            const float shine=.42f*harmonic*(1.f-.65f*dissolve);
            const float il=l+shine*knee(pitched[0],.82f);
            const float ir=r+shine*knee(pitched[1],.82f);
            for(uint32_t i=0;i<8;i++)
            {
                phase[i]+=speeds[i];if(phase[i]>=1.f)phase[i]-=1.f;
                const float tri=1.f-4.f*std::fabs(phase[i]-.5f);
                const float d=float(lengths[i])+depths[i]*tri;
                const uint32_t n=uint32_t(d);
                float y=0.f;
                if(valid>n)
                {
                    const uint32_t j=pos>=n?pos-n:capacity-(n-pos);
                    const uint32_t k=j==0?capacity-1:j-1;
                    y=lerp(lines[i][j],lines[i][k],d-float(n));
                }
                v[i]=y;lp[i]+=damp*(y-lp[i]);
            }
            // Normalized Walsh-Hadamard scattering, energy-preserving.
            std::array<float,8> m=lp;
            for(uint32_t stride=1;stride<8;stride*=2)
                for(uint32_t j=0;j<8;j+=2*stride)
                    for(uint32_t k=0;k<stride;k++)
                    {
                        const float u=m[j+k],w=m[j+k+stride];
                        m[j+k]=u+w;m[j+k+stride]=u-w;
                    }
            float ol=0.f,orr=0.f,ml=0.f,mr=0.f;
            const float inject=(.78f-.22f*a)*(1.f-.54f*dissolve);
            for(uint32_t i=0;i<8;i++)
            {
                const float sl=(i&4)?-1.f:1.f,sr=(i&1)?-1.f:1.f;
                const float f=norm*(inject*(sl*il+sr*ir)+decay*m[i]);
                lines[i][pos]=lerp(f,knee(f,.82f),dissolve);
                ml+=sl*v[i];mr+=sr*v[i];
                ol+=((i&2)?-1.f:1.f)*v[i];
                orr+=(((i^(i>>1))&1)?-1.f:1.f)*v[i];
            }
            if(++pos==capacity)pos=0;
            if(valid<capacity)++valid;
            const float level=norm*(.95f-.10f*a);
            out_next={{knee(.25f*smear_next[0]+level*ol+.23f*harmonic*pitched[0],.88f),
                       knee(.25f*smear_next[1]+level*orr+.23f*harmonic*pitched[1],.88f)}};
            // Independent, stronger wet monitor. Matched stereo projections
            // recover energy that the original orthogonal output taps reject.
            // None of this extra gain feeds the delay or the shimmer tank.
            const float sh_monitor=unit((a-.12f)/.88f);
            const float shimmer_monitor=sh_monitor*sh_monitor*(3.f-2.f*sh_monitor);
            presence_next={{
                .34f*smear_next[0]+norm*(.80f*ml+.60f*ol)+.75f*shimmer_monitor*pitched[0],
                .34f*smear_next[1]+norm*(.80f*mr+.60f*orr)+.75f*shimmer_monitor*pitched[1]
            }};
            // Late field only: no direct or early reflection taps. Further
            // stereo allpasses spread individual echoes over time; the lowpass
            // rounds transients without feeding this monitor back into the tank.
            const float cl=norm*(.80f*ml+.60f*ol);
            const float cr=norm*(.80f*mr+.60f*orr);
            const float dl=cloud_ap[3].tick(cloud_ap[2].tick(cloud_ap[1].tick(cloud_ap[0].tick(cl,263),421),677),947);
            const float dr=cloud_ap[7].tick(cloud_ap[6].tick(cloud_ap[5].tick(cloud_ap[4].tick(cr,311),487),743),997);
            cloud_lp[0]+=.16f*(dl-cloud_lp[0]);
            cloud_lp[1]+=.16f*(dr-cloud_lp[1]);
            cloud_next={{cloud_lp[0],cloud_lp[1]}};
        }
        stereo tick(stereo x,float a,float color)
        {
            // Average adjacent input samples, interpolate output at 96 kHz.
            if(!half)
            {
                input_prev=x;half=true;
                cloud={{lerp(cloud_prev[0],cloud_next[0],.5f),lerp(cloud_prev[1],cloud_next[1],.5f)}};
                presence={{lerp(presence_prev[0],presence_next[0],.5f),lerp(presence_prev[1],presence_next[1],.5f)}};
                smear={{lerp(smear_prev[0],smear_next[0],.5f),lerp(smear_prev[1],smear_next[1],.5f)}};
                return {{lerp(out_prev[0],out_next[0],.5f),lerp(out_prev[1],out_next[1],.5f)}};
            }
            half=false;
            out_prev=out_next;smear_prev=smear_next;smear=smear_prev;
            presence_prev=presence_next;presence=presence_prev;
            cloud_prev=cloud_next;cloud=cloud_prev;
            tank({{.5f*(x[0]+input_prev[0]),.5f*(x[1]+input_prev[1])}},a,color);
            return out_prev;
        }
        void clear()
        {
            for(auto& d:ap)d.clear();
            for(auto& d:cloud_ap)d.clear();
            octave.clear();
            pos=valid=0;lp.fill(0.f);
            for(uint32_t i=0;i<8;i++)phase[i]=float(i)*.125f;
            half=false;input_prev=out_prev=out_next=smear_prev=smear_next=smear={};
            presence_prev=presence_next=presence={};
            cloud_prev=cloud_next=cloud=cloud_lp={};
        }
    };
    halo_network* halo=nullptr;
    stereo* history=nullptr;
    uint32_t size=0,write=0,valid=0;
    uint32_t hold_anchor=0,hold_valid=0;
    bool frozen=false;
    float hold_mix=0.f,hold_step=0.f,hold_led=0.f;
    float sr=96000.f,maxdelay=1.f,alpha=0.f,fade_step=0.f;
    volatile bool clear_requested=false;
    struct reader
    {
        stereo d{{128.f,128.f}},goal{{128.f,128.f}},phase{{0.f,0.f}};
        stereo hold_phase{};
        int zone=-1;
        bool reverse=false,sync=false;
    };
    reader current{},next{};
    bool initialized=false,fading=false,alternating=false,alternate_reverse=false;
    int previous_playback=-1,zone=0,led_step=-1;
    uint32_t boot_frames=0;
    float fade=0.f,alternate_left=0.f;
    float mix_t=.5f,rep_t=0.f,halo_t=0.f;
    float warm_t=0.f,extreme_t=0.f,warm_v=0.f,extreme_v=0.f;
    float mix_v=.5f,rep_v=0.f,halo_v=0.f;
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
        hold_step=1.f/(.008f*sr);
        clear_requested=true;
    }
    void clear_memory(){clear_requested=true;}
    void reset()
    {
        write=valid=0;
        frozen=false;hold_mix=hold_led=0.f;hold_anchor=hold_valid=0;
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
    // Read the immutable recording from the captured write head. All zones
    // share the recording; each reader loops the selected recent interval.
    float held_tap(float delay,uint32_t ch) const
    {
        if(hold_valid<12)return 0.f;
        delay=std::clamp(delay,1.f,float(hold_valid-2));
        const uint32_t whole=uint32_t(delay);
        const uint32_t a=hold_anchor>=whole?hold_anchor-whole:size-(whole-hold_anchor);
        const uint32_t b=a==0?size-1:a-1;
        return lerp(history[a][ch],history[b][ch],delay-float(whole));
    }
    float held_read(reader& h,uint32_t ch)
    {
        if(hold_valid<16)return 0.f;
        const float len=std::clamp(h.d[ch],8.f,float(hold_valid-8)*.88f);
        const float overlap=std::min(len*.10f,sr*.008f);
        float p=h.hold_phase[ch];
        const float n=p*len;
        const float w=std::min(1.f,n/std::max(1.f,overlap));
        // Crossfade the continuation of the previous cycle into the start.
        const float d=h.reverse?4.f+n:len+overlap+4.f-n;
        const float old=h.reverse?len+4.f+n:overlap+4.f-n;
        const float y=w<1.f?lerp(held_tap(old,ch),held_tap(d,ch),w):held_tap(d,ch);
        p+=1.f/len;if(p>=1.f)p-=1.f;
        h.hold_phase[ch]=p;
        return y;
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
        if(ctl.freeze_toggle)
        {
            frozen=!frozen;
            if(frozen)
            {
                hold_anchor=write;hold_valid=valid;
                current.hold_phase.fill(.10f);next.hold_phase.fill(.10f);
            }
        }
        const float zpos=unit(ctl.k3)*8.f;
        const int candidate=std::min(7,static_cast<int>(zpos));
        if(!initialized || (candidate>zone && zpos>float(zone+1)+.035f)
                        || (candidate<zone && zpos<float(zone)-.035f))zone=candidate;
        mix_t=unit(ctl.k1);rep_t=unit(ctl.k2);halo_t=unit(ctl.k5);
        warm_t=ctl.sw2==1?1.f:0.f;
        extreme_t=ctl.sw2==2?1.f:0.f;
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
        // Startup animation is display-only, and never resets on memory clear.
        if(boot_frames<static_cast<uint32_t>(sr*3.f))
        {
            static constexpr std::array<numerus::color,4> palette={{
                {150,0,255},{0,90,255},{0,255,185},{255,0,145}
            }};
            const uint32_t phase=(boot_frames/static_cast<uint32_t>(sr*.15f))%4;
            boot_frames+=FRAME_COUNT;
            return {palette[phase],palette[(phase+1)%4],palette[(phase+2)%4],palette[(phase+3)%4]};
        }
        // Physical progression through 29 stable, two-color patterns.
        // Exact full colors match the centers of the eight actual zones.
        const float led_pos=std::clamp((zpos-.5f)*4.f,0.f,28.f);
        if(led_step<0)led_step=static_cast<int>(led_pos+.5f);
        if(led_pos>float(led_step)+.60f||led_pos<float(led_step)-.60f)
            led_step=std::clamp(static_cast<int>(led_pos+.5f),0,28);
        const uint32_t base=static_cast<uint32_t>(led_step)/4U;
        const uint32_t count=static_cast<uint32_t>(led_step)%4U;
        const auto a=zone_colors[base],b=zone_colors[std::min<uint32_t>(base+1U,7U)];
        // Soft breathing indication; the zone colors and ordering remain.
        float brightness=1.f;
        if(frozen)
        {
            hold_led+=float(FRAME_COUNT)/(sr*1.35f);
            if(hold_led>=1.f)hold_led-=1.f;
            const float tri=1.f-std::fabs(2.f*hold_led-1.f);
            brightness=.30f+.70f*tri*tri*(3.f-2.f*tri);
        }
        else hold_led=0.f;
        return {(count>0?b:a)*brightness,(count>1?b:a)*brightness,
                (count>2?b:a)*brightness,a*brightness};
    }
    stereo operator()(stereo in)
    {
        if(!initialized||!history||!halo)return in;
        mix_v+=alpha*(mix_t-mix_v);
        rep_v+=alpha*(rep_t-rep_v);
        halo_v+=alpha*(halo_t-halo_v);
        warm_v+=alpha*(warm_t-warm_v);
        extreme_v+=alpha*(extreme_t-extreme_v);
        lpcoef+=alpha*(lpcoef_t-lpcoef);
        hold_mix=std::clamp(hold_mix+(frozen?hold_step:-hold_step),0.f,1.f);
        stereo wet{};
        for(uint32_t c=0;c<2;c++)
        {
            float a=read(current,c);
            if(hold_mix>0.f)a=lerp(a,held_read(current,c),hold_mix);
            if(fading)
            {
                float b=read(next,c);
                if(hold_mix>0.f)b=lerp(b,held_read(next,c),hold_mix);
                a=lerp(a,b,fade);
            }
            wet[c]=a;
        }
        if(fading)
        {
            fade+=fade_step;
            if(fade>=1.f){current=next;fading=false;fade=0.f;}
        }
        // CLEAN preserves the V7 curve. WARM is compressive. EXTREME
        // deliberately crosses unity in the upper range of REPEATS.
        const float base=.997f*rep_v*(2.f-rep_v);
        const float regen=unit((rep_v-.52f)/.48f);
        const float fb=base+extreme_v*(.50f*regen*regen);
        stereo colored{};
        for(uint32_t c=0;c<2;c++)
        {
            low[c]+=lpcoef*(wet[c]-low[c]);
            const float hp=low[c]-prev[c]+.9993f*dc[c];
            prev[c]=low[c];dc[c]=hp;
            colored[c]=hp;
        }
        const stereo diffuse=halo->tick(colored,halo_v,lpcoef);
        // Keep the V4 repeat path exactly when HALO is zero. At higher
        // settings progressively re-inject the stereo diffusion and a small,
        // bounded fraction of the late tail, so later echoes become clouds.
        const float spread=halo_v*halo_v;
        const float reinject=.28f*spread;
        const float late=.12f*spread;
        // Faster wet onset and +8.9 dB nominal monitor gain; the extra
        // gain is outside all feedback loops and soft-limited before mixing.
        const float amount=halo_v*(2.f-halo_v);
        const float wet_gain=2.8f;
        const float morph=unit((halo_v-.42f)/.58f);
        const float dissolve=morph*morph*(3.f-2.f*morph);
        stereo out{};
        for(uint32_t c=0;c<2;c++)
        {
            const float early=knee(halo->smear[c],.88f);
            const float tail=knee(diffuse[c],.88f);
            const float loop=(1.f-reinject-late)*colored[c]+reinject*early+late*tail;
            // Stronger character comes from the write stage, with a bounded
            // nonlinear transfer. Returning REPEATS to zero stops regeneration.
            const float x=in[c]+fb*loop;
            const float warm=knee(1.30f*in[c]+fb*loop,.48f);
            const float extreme=knee(2.10f*in[c]+fb*loop,.18f);
            const float clean=knee(x,.94f);
            const float w=warm_v,e=extreme_v;
            if(!frozen)history[write][c]=std::clamp(clean*(1.f-w-e)+w*warm+e*extreme,-.96f,.96f);
            const float late_cloud=3.8f*halo->cloud[c];
            const float audible_halo=knee(lerp(wet_gain*halo->presence[c],late_cloud,dissolve),.84f);
            const float effected=lerp(colored[c],audible_halo,amount);
            out[c]=std::clamp(lerp(in[c],effected,mix_v),-.99999f,.99999f);
        }
        if(!frozen)
        {
            if(++write==size)write=0;
            if(valid<size)++valid;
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
