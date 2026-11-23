#ifndef BEAMFORMER_H
#define BEAMFORMER_H
#include <stdint.h>
void beamformer_init(void);
/* GCC-PHAT produces correlation lags relative to channel 0; 
   equivalent causal delay = 96 + lag. */
void beamformer_set_lags(const float lags[4]);
void beamformer_process(const int16_t *in4, int16_t *mono, uint16_t frames);
#endif
