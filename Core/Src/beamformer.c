#include "beamformer.h"
#include "stm32l4xx.h"
#include <limits.h>

#define BEAMFORMER_ZERO_ANGLE_EPSILON_DEG 0.0001f

volatile uint8_t beamformer_enabled = 1U;
volatile float beamformer_doa_deg = 0.0f;
volatile int16_t beamformer_interboard_offset_samples = 0;
volatile uint32_t beamformer_frame_count = 0U;
volatile uint32_t beamformer_execution_cycles = 0U;
volatile uint32_t beamformer_max_execution_cycles = 0U;
volatile float beamformer_execution_us = 0.0f;
volatile float beamformer_max_execution_us = 0.0f;

static int16_t beamformer_clamp_int16(int32_t value)
{
    if (value > INT16_MAX) return INT16_MAX;
    if (value < INT16_MIN) return INT16_MIN;
    return (int16_t)value;
}

void beamformer_init(void)
{
    beamformer_enabled = 1U;
    beamformer_doa_deg = 0.0f;
    beamformer_interboard_offset_samples = 0;
    beamformer_frame_count = 0U;
    beamformer_execution_cycles = 0U;
    beamformer_max_execution_cycles = 0U;
    beamformer_execution_us = 0.0f;
    beamformer_max_execution_us = 0.0f;
}

int beamformer_process(const int16_t *remote_samples,
                       const int16_t *local_samples,
                       int16_t *output_samples,
                       uint16_t frames)
{
    uint32_t start_cycles;
    uint32_t elapsed_cycles;

    if (beamformer_enabled == 0U ||
        remote_samples == 0 || local_samples == 0 ||
        output_samples == 0 || frames != BEAMFORMER_INPUT_SAMPLES)
    {
        return 0;
    }

    /* Board spacing is unknown, so only the zero-angle geometry is valid. */
    if (beamformer_doa_deg > BEAMFORMER_ZERO_ANGLE_EPSILON_DEG ||
        beamformer_doa_deg < -BEAMFORMER_ZERO_ANGLE_EPSILON_DEG)
    {
        return 0;
    }

    start_cycles = DWT->CYCCNT;

    for (uint32_t i = 0U; i < BEAMFORMER_INPUT_SAMPLES; i++)
    {
        int32_t local_index = (int32_t)i +
                              (int32_t)beamformer_interboard_offset_samples;
        int32_t sum;

        /* Clamp the optional integer inter-board offset at frame edges. */
        if (local_index < 0) local_index = 0;
        if (local_index >= (int32_t)BEAMFORMER_INPUT_SAMPLES)
        {
            local_index = (int32_t)BEAMFORMER_INPUT_SAMPLES - 1;
        }

        sum = (int32_t)remote_samples[2U * i] +
              (int32_t)remote_samples[2U * i + 1U] +
              (int32_t)local_samples[2U * (uint32_t)local_index] +
              (int32_t)local_samples[2U * (uint32_t)local_index + 1U];

        output_samples[i] = beamformer_clamp_int16(sum / 4);
    }

    elapsed_cycles = DWT->CYCCNT - start_cycles;
    beamformer_execution_cycles = elapsed_cycles;
    if (elapsed_cycles > beamformer_max_execution_cycles)
    {
        beamformer_max_execution_cycles = elapsed_cycles;
    }
    beamformer_execution_us =
        ((float)elapsed_cycles * 1000000.0f) / (float)SystemCoreClock;
    if (beamformer_execution_us > beamformer_max_execution_us)
    {
        beamformer_max_execution_us = beamformer_execution_us;
    }
    beamformer_frame_count++;

    return 1;
}
