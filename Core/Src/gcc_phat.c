#include "gcc_phat.h"
#include "arm_math.h"
#include "stm32l4xx.h"
#include <math.h>
#include <stddef.h>

#define GCC_STAGE_IDLE       0U
#define GCC_STAGE_FFT_CH0    1U
#define GCC_STAGE_FFT_CH1    2U
#define GCC_STAGE_PHAT       3U
#define GCC_STAGE_IFFT       4U
#define GCC_STAGE_SEARCH     5U

#define GCC_PI                3.14159265358979323846f
#define GCC_MIN_RMS           12.0f
#define GCC_EPSILON           1.0e-12f

static arm_rfft_fast_instance_f32 fft_instance;
static float fft_input[2][GCC_FFT_LENGTH];
static float fft_spectrum[2][GCC_FFT_LENGTH];
static float phat_spectrum[GCC_FFT_LENGTH];
static float correlation[GCC_FFT_LENGTH];
static float window_coefficients[GCC_INPUT_SAMPLES];
static uint8_t stage = GCC_STAGE_IDLE;
static uint8_t active_pair = GCC_PAIR_12;
static uint8_t result_available = 0U;
static uint32_t calculation_cycles_accum = 0U;

volatile float tdoa_12_samples = 0.0f;
volatile float tdoa_12_us = 0.0f;
volatile float tdoa_34_samples = 0.0f;
volatile float tdoa_34_us = 0.0f;
volatile uint32_t gcc_update_count = 0U;
volatile uint32_t gcc_update_count_12 = 0U;
volatile uint32_t gcc_update_count_34 = 0U;
volatile uint8_t gcc_result_valid_12 = 0U;
volatile uint8_t gcc_result_valid_34 = 0U;
volatile uint32_t gcc_execution_cycles = 0U;
volatile uint32_t gcc_max_execution_cycles = 0U;
volatile float gcc_execution_us = 0.0f;
volatile float gcc_max_execution_us = 0.0f;
volatile uint32_t gcc_feed_skipped = 0U;

static int gcc_max_lag_samples(void)
{
    const float max_delay_samples =
        (GCC_MIC_SPACING_MM * 0.001f / GCC_SOUND_SPEED_MPS) *
        GCC_SAMPLE_RATE_HZ;
    int max_lag = (int)ceilf(max_delay_samples);

    if (max_lag < 1) max_lag = 1;
    if (max_lag > (int)(GCC_FFT_LENGTH / 2U - 1U))
    {
        max_lag = (int)(GCC_FFT_LENGTH / 2U - 1U);
    }
    return max_lag;
}

static void gcc_enable_dwt(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static void gcc_record_execution(void)
{
    const uint32_t elapsed = calculation_cycles_accum;

    gcc_execution_cycles = elapsed;
    if (elapsed > gcc_max_execution_cycles)
    {
        gcc_max_execution_cycles = elapsed;
    }

    gcc_execution_us =
        ((float)elapsed * 1000000.0f) / (float)SystemCoreClock;
    if (gcc_execution_us > gcc_max_execution_us)
    {
        gcc_max_execution_us = gcc_execution_us;
    }
}

static void gcc_compute_phat(void)
{
    /* Y * conj(X): positive lag means channel 1 is delayed relative to 0. */
    phat_spectrum[0] = 0.0f;
    phat_spectrum[1] = 0.0f;

    for (uint32_t k = 1U; k < GCC_FFT_LENGTH / 2U; k++)
    {
        const float x_re = fft_spectrum[0][2U * k];
        const float x_im = fft_spectrum[0][2U * k + 1U];
        const float y_re = fft_spectrum[1][2U * k];
        const float y_im = fft_spectrum[1][2U * k + 1U];
        const float re = y_re * x_re + y_im * x_im;
        const float im = y_im * x_re - y_re * x_im;
        const float magnitude = sqrtf(re * re + im * im);

        if (magnitude > GCC_EPSILON)
        {
            phat_spectrum[2U * k] = re / magnitude;
            phat_spectrum[2U * k + 1U] = im / magnitude;
        }
        else
        {
            phat_spectrum[2U * k] = 0.0f;
            phat_spectrum[2U * k + 1U] = 0.0f;
        }
    }

    /* CMSIS-DSP's packed real FFT stores Nyquist at element 1. */
    {
        const float x_re = fft_spectrum[0][1];
        const float y_re = fft_spectrum[1][1];
        const float re = y_re * x_re;
        const float magnitude = fabsf(re);
        phat_spectrum[1] =
            (magnitude > GCC_EPSILON) ? (re / magnitude) : 0.0f;
    }
}

static void gcc_finish_calculation(void)
{
    const int max_lag = gcc_max_lag_samples();
    float peak = 0.0f;
    float mean = 0.0f;
    uint16_t best_index = 0U;
    uint32_t candidate_count = 0U;

    for (int lag = -max_lag; lag <= max_lag; lag++)
    {
        const uint16_t index = (uint16_t)((lag >= 0) ?
            lag : (int)GCC_FFT_LENGTH + lag);
        const float value = fabsf(correlation[index]);

        mean += value;
        candidate_count++;
        if (value > peak)
        {
            peak = value;
            best_index = index;
        }
    }

    mean /= (float)candidate_count;

    if (peak <= GCC_EPSILON || peak < (2.0f * mean))
    {
        if (active_pair == GCC_PAIR_12)
        {
            gcc_result_valid_12 = 0U;
        }
        else
        {
            gcc_result_valid_34 = 0U;
        }
        stage = GCC_STAGE_IDLE;
        result_available = 0U;
        return;
    }

    {
        const uint16_t left_index =
            (uint16_t)((best_index + GCC_FFT_LENGTH - 1U) % GCC_FFT_LENGTH);
        const uint16_t right_index =
            (uint16_t)((best_index + 1U) % GCC_FFT_LENGTH);
        const float left = fabsf(correlation[left_index]);
        const float middle = fabsf(correlation[best_index]);
        const float right = fabsf(correlation[right_index]);
        const float denominator = left - 2.0f * middle + right;
        float fraction = 0.0f;
        const int integer_lag = (best_index <= GCC_FFT_LENGTH / 2U) ?
            (int)best_index : (int)best_index - (int)GCC_FFT_LENGTH;

        if (fabsf(denominator) > GCC_EPSILON)
        {
            fraction = 0.5f * (left - right) / denominator;
            if (fraction > 0.5f) fraction = 0.5f;
            if (fraction < -0.5f) fraction = -0.5f;
        }

        const float tdoa_samples = (float)integer_lag + fraction;
        const float tdoa_us = tdoa_samples * 1000000.0f /
                              GCC_SAMPLE_RATE_HZ;

        if (active_pair == GCC_PAIR_12)
        {
            tdoa_12_samples = tdoa_samples;
            tdoa_12_us = tdoa_us;
            gcc_update_count_12++;
            gcc_result_valid_12 = 1U;
        }
        else
        {
            tdoa_34_samples = tdoa_samples;
            tdoa_34_us = tdoa_us;
            gcc_update_count_34++;
            gcc_result_valid_34 = 1U;
        }

        result_available = 1U;
        gcc_update_count++;
    }

    stage = GCC_STAGE_IDLE;
}

void gcc_phat_init(void)
{
    (void)arm_rfft_fast_init_f32(&fft_instance, GCC_FFT_LENGTH);
    gcc_enable_dwt();

    for (uint32_t i = 0; i < GCC_INPUT_SAMPLES; i++)
    {
        const float phase =
            GCC_PI * (float)i / (float)(GCC_INPUT_SAMPLES - 1U);
        window_coefficients[i] = 0.5f - 0.5f * cosf(phase);
    }

    stage = GCC_STAGE_IDLE;
    active_pair = GCC_PAIR_12;
    result_available = 0U;
    calculation_cycles_accum = 0U;
    tdoa_12_samples = 0.0f;
    tdoa_12_us = 0.0f;
    tdoa_34_samples = 0.0f;
    tdoa_34_us = 0.0f;
    gcc_update_count = 0U;
    gcc_update_count_12 = 0U;
    gcc_update_count_34 = 0U;
    gcc_result_valid_12 = 0U;
    gcc_result_valid_34 = 0U;
    gcc_execution_cycles = 0U;
    gcc_max_execution_cycles = 0U;
    gcc_execution_us = 0.0f;
    gcc_max_execution_us = 0.0f;
    gcc_feed_skipped = 0U;
}

int gcc_phat_feed_pair(const int16_t *interleaved_stereo,
                       uint16_t frames,
                       uint8_t pair)
{
    float channel_power[2] = {0.0f, 0.0f};
    float channel_mean[2] = {0.0f, 0.0f};
    uint32_t stage_start_cycles;

    if (stage != GCC_STAGE_IDLE || frames != GCC_INPUT_SAMPLES ||
        (pair != GCC_PAIR_12 && pair != GCC_PAIR_34))
    {
        gcc_feed_skipped++;
        return 0;
    }

    active_pair = pair;
    calculation_cycles_accum = 0U;
    stage_start_cycles = DWT->CYCCNT;

    /* Copy and preprocess the frame before the next SPI transaction can
       reuse the receiver's rx_frame storage. */
    for (uint32_t i = 0; i < GCC_INPUT_SAMPLES; i++)
    {
        channel_mean[0] += (float)interleaved_stereo[2U * i];
        channel_mean[1] += (float)interleaved_stereo[2U * i + 1U];
    }
    channel_mean[0] /= (float)GCC_INPUT_SAMPLES;
    channel_mean[1] /= (float)GCC_INPUT_SAMPLES;

    for (uint32_t i = 0; i < GCC_INPUT_SAMPLES; i++)
    {
        const float centered0 =
            (float)interleaved_stereo[2U * i] - channel_mean[0];
        const float centered1 =
            (float)interleaved_stereo[2U * i + 1U] - channel_mean[1];

        channel_power[0] += centered0 * centered0;
        channel_power[1] += centered1 * centered1;
        fft_input[0][i] = centered0 * window_coefficients[i];
        fft_input[1][i] = centered1 * window_coefficients[i];
    }

    calculation_cycles_accum += DWT->CYCCNT - stage_start_cycles;

    if ((channel_power[0] / (float)GCC_INPUT_SAMPLES) <
            (GCC_MIN_RMS * GCC_MIN_RMS) ||
        (channel_power[1] / (float)GCC_INPUT_SAMPLES) <
            (GCC_MIN_RMS * GCC_MIN_RMS))
    {
        if (active_pair == GCC_PAIR_12)
        {
            gcc_result_valid_12 = 0U;
        }
        else
        {
            gcc_result_valid_34 = 0U;
        }
        gcc_record_execution();
        result_available = 0U;
        /* The pair was accepted and measured, but rejected for low RMS. */
        return 1;
    }

    stage_start_cycles = DWT->CYCCNT;
    for (uint32_t i = GCC_INPUT_SAMPLES; i < GCC_FFT_LENGTH; i++)
    {
        fft_input[0][i] = 0.0f;
        fft_input[1][i] = 0.0f;
    }
    calculation_cycles_accum += DWT->CYCCNT - stage_start_cycles;

    stage = GCC_STAGE_FFT_CH0;
    return 1;
}

int gcc_phat_feed(const int16_t *interleaved_stereo, uint16_t frames)
{
    return gcc_phat_feed_pair(interleaved_stereo, frames, GCC_PAIR_12);
}

void gcc_phat_tick(void)
{
    uint8_t stage_before;
    uint32_t stage_start_cycles;

    if (stage == GCC_STAGE_IDLE)
    {
        return;
    }

    stage_before = stage;
    stage_start_cycles = DWT->CYCCNT;

    switch (stage)
    {
        case GCC_STAGE_FFT_CH0:
            arm_rfft_fast_f32(&fft_instance, fft_input[0],
                              fft_spectrum[0], 0);
            stage = GCC_STAGE_FFT_CH1;
            break;

        case GCC_STAGE_FFT_CH1:
            arm_rfft_fast_f32(&fft_instance, fft_input[1],
                              fft_spectrum[1], 0);
            stage = GCC_STAGE_PHAT;
            break;

        case GCC_STAGE_PHAT:
            gcc_compute_phat();
            stage = GCC_STAGE_IFFT;
            break;

        case GCC_STAGE_IFFT:
            arm_rfft_fast_f32(&fft_instance, phat_spectrum,
                              correlation, 1);
            stage = GCC_STAGE_SEARCH;
            break;

        case GCC_STAGE_SEARCH:
            gcc_finish_calculation();
            break;

        default:
            stage = GCC_STAGE_IDLE;
            break;
    }

    calculation_cycles_accum += DWT->CYCCNT - stage_start_cycles;

    if (stage_before == GCC_STAGE_SEARCH && stage == GCC_STAGE_IDLE)
    {
        gcc_record_execution();
    }
}

int gcc_phat_ready(void)
{
    return result_available != 0U;
}

void gcc_phat_get_tdoa(float *samples, float *microseconds)
{
    if (samples != NULL) *samples = tdoa_12_samples;
    if (microseconds != NULL) *microseconds = tdoa_12_us;
}
