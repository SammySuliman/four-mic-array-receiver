#ifndef BEAMFORMER_H
#define BEAMFORMER_H

#include <stdint.h>

#define BEAMFORMER_INPUT_SAMPLES 256U

void beamformer_init(void);

/*
 * Process one four-microphone frame:
 *   remote_samples[2*i]     = M1 (A1 mic 0)
 *   remote_samples[2*i + 1] = M2 (A1 mic 1)
 *   local_samples[2*i]       = M3 (A2 mic 0)
 *   local_samples[2*i + 1]   = M4 (A2 mic 1)
 *
 * Returns 1 when four-microphone beamforming was performed, or 0 when
 * diagnostic bypass is requested or the selected steering configuration is
 * not implemented yet.
 */
int beamformer_process(const int16_t *remote_samples,
                       const int16_t *local_samples,
                       int16_t *output_samples,
                       uint16_t frames);

extern volatile uint8_t beamformer_enabled;
extern volatile float beamformer_doa_deg;
extern volatile int16_t beamformer_interboard_offset_samples;
extern volatile uint32_t beamformer_frame_count;
extern volatile uint32_t beamformer_execution_cycles;
extern volatile uint32_t beamformer_max_execution_cycles;
extern volatile float beamformer_execution_us;
extern volatile float beamformer_max_execution_us;

#endif
