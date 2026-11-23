#ifndef GCC_PHAT_H
#define GCC_PHAT_H
#include <stdint.h>
#define GCC_N 512U
#define GCC_CHANNELS 4U
/* This implementation is incremental: call tick() repeatedly in the main loop. */
void gcc_phat_init(void);
/* Feed interleaved [TX0,TX1,RX0,RX1] 256-sample frames. Returns 1 if accepted. */
int gcc_phat_feed(const int16_t *four_ch, uint16_t frames);
/* A bounded amount of work per call, no blocking SPI/UART inside. */
void gcc_phat_tick(void);
int gcc_phat_ready(void);
void gcc_phat_get_delays(float delays_samples[4]);
extern volatile uint32_t gcc_calibrations_ok;
extern volatile uint32_t gcc_calibrations_bad;
extern volatile uint32_t gcc_feed_skipped;
#endif
