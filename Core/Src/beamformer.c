#include "beamformer.h"
#include <math.h>
#include <string.h>
#define RING 512U
#define CENTER_DELAY 96.0f
#define HP_ALPHA 0.002f
static float ring[4][RING];
static float dc[4], delay_samples[4];
static uint16_t write_pos;
static int16_t clip16(float x){
    if(x>32767.f)return 32767;
    if(x< -32768.f)return -32768;
    return (int16_t)x;
}
void beamformer_init(void){
    memset(ring,0,sizeof(ring));memset(dc,0,sizeof(dc));
    write_pos=0;
    for(int c=0;c<4;c++)delay_samples[c]=CENTER_DELAY;
}
void beamformer_set_lags(const float lags[4]){
    /* Positive GCC peak for channel i means its samples LEAD reference;
       to align causally, channel i receives additional delay. */
    for(int c=0;c<4;c++){
        float d=CENTER_DELAY+lags[c];
        if(d<0.f)d=0.f;
        if(d>194.f)d=194.f;
        delay_samples[c]=d;
    }
}
void beamformer_process(const int16_t *in4,int16_t *mono,uint16_t frames){
    for(uint16_t i=0;i<frames;i++){
        for(int c=0;c<4;c++){
            float x=(float)in4[4*i+c];
            dc[c]+=HP_ALPHA*(x-dc[c]);
            ring[c][write_pos]=x-dc[c];
        }
        float sum=0.f;
        for(int c=0;c<4;c++){
            float d=delay_samples[c];
            int di=(int)d;
            float frac=d-di;
            uint16_t k=(uint16_t)((write_pos+RING-(uint16_t)di)%RING);
            uint16_t prev=(uint16_t)((k+RING-1U)%RING);
            sum+=(1.f-frac)*ring[c][k]+frac*ring[c][prev];
        }
        mono[i]=clip16(sum*0.25f);
        write_pos=(uint16_t)((write_pos+1U)%RING);
    }
}
