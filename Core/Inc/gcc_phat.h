#ifndef GCC_PHAT_H
#define GCC_PHAT_H

#include <stdint.h>

#define GCC_INPUT_SAMPLES          256U
#define GCC_FFT_LENGTH             512U
#define GCC_UPDATE_INTERVAL_FRAMES 6U
#define GCC_SAMPLE_RATE_HZ         16000.0f
#define GCC_PAIR_12                0U
#define GCC_PAIR_34                1U

/*
 * Set this to the measured center-to-center spacing of A1's two microphones.
 * This value is the measured center-to-center spacing of the microphone pair.
 */
#define GCC_MIC_SPACING_MM         21.0f
#define GCC_SOUND_SPEED_MPS        343.0f

/* Incremental processing: call gcc_phat_tick() from the main loop. */
void gcc_phat_init(void);

/* Feed one interleaved stereo frame for the selected microphone pair. */
int gcc_phat_feed_pair(const int16_t *interleaved_stereo,
                       uint16_t frames,
                       uint8_t pair);

/* Backward-compatible A1 pair (12) entry point. */
int gcc_phat_feed(const int16_t *interleaved_stereo, uint16_t frames);

/* A bounded amount of work per call; no SPI/UART occurs here. */
void gcc_phat_tick(void);

int gcc_phat_ready(void);

/* Positive TDOA means A1 mic 1 receives the sound later than A1 mic 0. */
void gcc_phat_get_tdoa(float *samples, float *microseconds);

extern volatile float tdoa_12_samples;
extern volatile float tdoa_12_us;
extern volatile float tdoa_34_samples;
extern volatile float tdoa_34_us;
extern volatile uint32_t gcc_update_count;
extern volatile uint32_t gcc_update_count_12;
extern volatile uint32_t gcc_update_count_34;
extern volatile uint8_t gcc_result_valid_12;
extern volatile uint8_t gcc_result_valid_34;
extern volatile uint32_t gcc_execution_cycles;
extern volatile uint32_t gcc_max_execution_cycles;
extern volatile float gcc_execution_us;
extern volatile float gcc_max_execution_us;
extern volatile uint32_t gcc_feed_skipped;

#endif
