#ifndef MONO_AUDIO_FRAME_H
#define MONO_AUDIO_FRAME_H
#include <stdint.h>
#include "audio_frame.h"
/* New UART output format; SPI AudioFrame_t is UNCHANGED. */
#define MONO_MAGIC_0 0xBCU
#define MONO_MAGIC_1 0x42U
#define MONO_PAYLOAD_BYTES (AUDIO_FRAME_SAMPLES*2U)
#define MONO_TOTAL_BYTES (6U+MONO_PAYLOAD_BYTES+2U)
#if defined(__GNUC__)
#define MONO_PACKED __attribute__((packed))
#else
#define MONO_PACKED
#endif
typedef struct MONO_PACKED {
    uint8_t magic0,magic1;
    uint16_t frame_id;
    uint16_t payload_size;
    int16_t samples[AUDIO_FRAME_SAMPLES];
    uint16_t checksum;
} MonoAudioFrame_t;
typedef char mono_frame_size_check[(sizeof(MonoAudioFrame_t)==MONO_TOTAL_BYTES)?1:-1];
#endif
