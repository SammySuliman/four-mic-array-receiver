#include "gcc_phat.h"
#include <math.h>
#include <string.h>
/* Portable FFT, avoids adding CMSIS-DSP build dependencies. Optimize later. */
#define PI_F 3.14159265358979323846f
#define BUDGET 256U
#define MAX_ABS_LAG 96 /* +/- 6 ms at 16 kHz; widen for large inter-board offsets */
#define MIN_PEAK_TO_MEAN 3.5f
#define MIN_AC_RMS 12.0f
#define CAL_WINDOWS 3

typedef struct {float re, im;} Cpx;
static int16_t capture[4][GCC_N];
static Cpx spectrum[4][GCC_N];
static Cpx workspace[GCC_N];
static Cpx twiddle[GCC_N/2];
static float hann[GCC_N];
static float trial[4], accum[4];
static float result[4];
static uint16_t filled;
static uint16_t pos, fft_len, butterfly, pair;
static uint8_t stage, fft_chan, windows_ok, have_result;
static uint8_t capturing, computing;
static float peak_power, rms_power;
volatile uint32_t gcc_calibrations_ok=0, gcc_calibrations_bad=0, gcc_feed_skipped=0;
/* stages: 0 idle; 1 prepare channel FFT; 2 forward butterfly;
 * 3 prepare inverse correlation; 4 PHAT bins; 5 inverse butterfly;
 * 6 find peak; 7 finish window. */
static uint16_t bitrev9(uint16_t a) {
    uint16_t b=0;
    for(uint16_t i=0;i<9;i++){b=(uint16_t)((b<<1)|(a&1U));a>>=1;}
    return b;
}
static void fft_step(Cpx *data, uint16_t len, uint16_t b, int inverse) {
    const uint16_t half=(uint16_t)(len/2U);
    const uint16_t base=(uint16_t)((b/half)*len);
    const uint16_t j=(uint16_t)(b%half);
    Cpx w=twiddle[j*(GCC_N/len)];
    if(inverse) w.im=-w.im;
    const Cpx v=data[base+j+half];
    const float tr=v.re*w.re-v.im*w.im;
    const float ti=v.re*w.im+v.im*w.re;
    const Cpx u=data[base+j];
    data[base+j].re=u.re+tr;data[base+j].im=u.im+ti;
    data[base+j+half].re=u.re-tr;data[base+j+half].im=u.im-ti;
}
void gcc_phat_init(void) {
    for(uint16_t k=0;k<GCC_N/2;k++) {
        const float a=-2.f*PI_F*k/GCC_N;
        twiddle[k].re=cosf(a);twiddle[k].im=sinf(a);
    }
    for(uint16_t i=0;i<GCC_N;i++) hann[i]=0.5f-0.5f*cosf((2.f*PI_F*i)/(GCC_N-1));
    filled=0;stage=0;fft_chan=0;pair=1;
    capturing=1;computing=0;windows_ok=0;have_result=0;
    memset(accum,0,sizeof(accum));memset(result,0,sizeof(result));
}
int gcc_phat_feed(const int16_t *four_ch,uint16_t frames) {
    if (!capturing || computing){gcc_feed_skipped++;return 0;}
    if(frames>GCC_N-filled) {filled=0;return 0;}
    for(uint16_t i=0;i<frames;i++)
        for(uint16_t c=0;c<4;c++)capture[c][filled+i]=four_ch[4U*i+c];
    filled=(uint16_t)(filled+frames);
    if(filled==GCC_N){capturing=0;computing=1;stage=1;fft_chan=0;pair=1;}
    return 1;
}
void gcc_phat_tick(void) {
    if(!computing) return;
    uint16_t work=0;
    while(work++<BUDGET && computing) {
        if(stage==1) {
            float mean=0.f, power=0.f;
            for(uint16_t i=0;i<GCC_N;i++)mean+=capture[fft_chan][i];
            mean/=GCC_N;
            for(uint16_t i=0;i<GCC_N;i++) {
                float v=(float)capture[fft_chan][i]-mean;
                power+=v*v;
                /* Hann window minimizes spectral leakage */
                float h=hann[i];
                uint16_t j=bitrev9(i);
                spectrum[fft_chan][j].re=v*h;
                spectrum[fft_chan][j].im=0.f;
            }
            if(power/GCC_N<MIN_AC_RMS*MIN_AC_RMS){
                gcc_calibrations_bad++;computing=0;capturing=1;filled=0;return;
            }
            fft_len=2;butterfly=0;stage=2;
        } else if(stage==2) {
            fft_step(spectrum[fft_chan],fft_len,butterfly++,0);
            if(butterfly==GCC_N/2){butterfly=0;fft_len*=2U;
                if(fft_len>GCC_N){fft_chan++;stage=(fft_chan==4)?3:1;}}
        } else if(stage==3) {
            pos=0;stage=4;
        } else if(stage==4) {
            /* FFT(x0)*conj(FFT(xi)) : correlation lag convention */
            const Cpx a=spectrum[0][pos],b=spectrum[pair][pos];
            const float re=a.re*b.re+a.im*b.im;
            const float im=a.im*b.re-a.re*b.im;
            const float mag=sqrtf(re*re+im*im);
            const float inv=1.f/(mag+1e-5f);
            workspace[bitrev9(pos)].re=re*inv;
            workspace[bitrev9(pos)].im=im*inv;
            if(++pos==GCC_N){fft_len=2;butterfly=0;stage=5;}
        } else if(stage==5) {
            fft_step(workspace,fft_len,butterfly++,1);
            if(butterfly==GCC_N/2){butterfly=0;fft_len*=2U;
                if(fft_len>GCC_N){pos=0;peak_power=0;rms_power=0;stage=6;}}
        } else if(stage==6) {
            /* GCC result: only physically/temporally plausible peak range */
            if(pos==0){
                float best=0.f;uint16_t kbest=0;
                for(uint16_t k=0;k<GCC_N;k++){
                    int lag=(k<=GCC_N/2)?(int)k:(int)k-(int)GCC_N;
                    if(lag > MAX_ABS_LAG || lag < -MAX_ABS_LAG)continue;
                    float a=fabsf(workspace[k].re);
                    rms_power+=a;
                    if(a>best){best=a;kbest=k;}
                }
                peak_power=best;
                float avg=rms_power/(2*MAX_ABS_LAG+1);
                if(best<MIN_PEAK_TO_MEAN*avg){
                    gcc_calibrations_bad++;computing=0;capturing=1;filled=0;return;
                }
                /* Sub-sample parabolic peak interpolation, using correlation magnitude. */
                uint16_t kl=(uint16_t)((kbest+GCC_N-1)%GCC_N), kr=(uint16_t)((kbest+1)%GCC_N);
                float left=fabsf(workspace[kl].re),mid=fabsf(workspace[kbest].re),right=fabsf(workspace[kr].re);
                float denom=left-2.f*mid+right;
                float fraction=(fabsf(denom)>1e-7f)?0.5f*(left-right)/denom:0.f;
                if(fraction>0.5f)fraction=0.5f;
                if(fraction< -0.5f)fraction= -0.5f;
                int lag=(kbest<=GCC_N/2)?(int)kbest:(int)kbest-(int)GCC_N;
                trial[pair]=(float)lag+fraction;
                pair++;
                if(pair==4){stage=7;}else{stage=3;}
            }
        } else if(stage==7) {
            /* Window-to-window consistency: a single corrupted peak is not enough. */
            int consistent=1;
            if(windows_ok>0)for(uint16_t c=1;c<4;c++)
                if(fabsf(trial[c]-(accum[c]/windows_ok))>2.0f) consistent=0;
            if(!consistent){windows_ok=0;memset(accum,0,sizeof(accum));gcc_calibrations_bad++;}
            else {for(uint16_t c=1;c<4;c++)accum[c]+=trial[c];windows_ok++;}
            if(windows_ok>=CAL_WINDOWS){
                result[0]=0;
                for(uint16_t c=1;c<4;c++)result[c]=accum[c]/CAL_WINDOWS;
                have_result=1;gcc_calibrations_ok++;computing=0;capturing=0;filled=0;
            }else{computing=0;capturing=1;filled=0;}
        }
    }
}
int gcc_phat_ready(void){return have_result!=0;}
void gcc_phat_get_delays(float out[4]){for(uint16_t i=0;i<4;i++)out[i]=result[i];}
