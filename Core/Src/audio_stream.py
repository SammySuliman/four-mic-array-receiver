"""Record validated beamformed packets from the receiver board.

The receiver firmware must forward each valid SPI AudioFrame_t packet to a
PC-facing serial port for this script to read it. This script does not access
SPI directly through the STM32 board's GPIO pins.

BeamformedAudioFrame_t wire format, little-endian:
    uint8_t  magic0       = 0xBE
    uint8_t  magic1       = 0xEF
    uint16_t frame_id
    uint16_t payload_size = 512
    int16_t  samples[256]
    uint16_t checksum     (sum of the first 518 bytes)
"""

import argparse
import struct
import sys
import time
import wave

import numpy as np
import serial
import serial.tools.list_ports
from serial.serialutil import SerialException


AUDIO_FRAME_SAMPLES = 256
AUDIO_BYTES_PER_SAMPLE = 2
HEADER_SIZE = 6
CHECKSUM_SIZE = 2
PACKET_FORMATS = {
    b"\xBC\x42": (1, AUDIO_FRAME_SAMPLES * AUDIO_BYTES_PER_SAMPLE),
    b"\xCC\x33": (4, AUDIO_FRAME_SAMPLES * 4 * AUDIO_BYTES_PER_SAMPLE),
}
SAMPLE_RATE = 16000


def find_stm32_port():
    ports = list(serial.tools.list_ports.comports())
    for port in ports:
        description = (port.description or "").lower()
        manufacturer = (port.manufacturer or "").lower()
        if "stm32" in description or "stm32" in manufacturer:
            return port.device
        if "usb serial" in description or "virtual com" in description:
            return port.device

    if len(ports) == 1:
        return ports[0].device

    return None


def checksum_u8(data):
    return sum(data) & 0xFFFF


def extract_frame(buffer):
    """Return (frame_id, samples, channel_count) for a valid packet."""
    while True:
        matches = [(buffer.find(magic), magic)
                   for magic in PACKET_FORMATS]
        matches = [(index, magic) for index, magic in matches if index >= 0]
        magic_index, magic = min(matches, default=(-1, None),
                                  key=lambda item: item[0])
        if magic_index < 0:
            # Keep a possible first magic byte for the next serial read.
            if any(buffer[-1:] == candidate[:1]
                   for candidate in PACKET_FORMATS):
                del buffer[:-1]
            else:
                buffer.clear()
            return None

        if magic_index:
            del buffer[:magic_index]

        channel_count, payload_size_expected = PACKET_FORMATS[magic]
        frame_size = HEADER_SIZE + payload_size_expected + CHECKSUM_SIZE
        if len(buffer) < frame_size:
            return None

        candidate = bytes(buffer[:frame_size])
        frame_id, payload_size = struct.unpack_from("<HH", candidate, 2)
        received_checksum = struct.unpack_from("<H", candidate, frame_size - 2)[0]

        if payload_size != payload_size_expected:
            del buffer[:2]
            continue

        if checksum_u8(candidate[:-CHECKSUM_SIZE]) != received_checksum:
            # Discard one byte and search again so a corrupted frame can be
            # recovered without restarting the script.
            del buffer[:1]
            continue

        samples = np.frombuffer(
            candidate[HEADER_SIZE:HEADER_SIZE + payload_size_expected],
            dtype="<i2",
        ).copy()
        del buffer[:frame_size]
        return frame_id, samples, channel_count


def parse_args():
    parser = argparse.ArgumentParser(
        description="Record validated STM32 receiver audio frames to WAV."
    )
    parser.add_argument("--port", help="Receiver PC serial port, e.g. COM7")
    parser.add_argument("--baud", type=int, default=2000000)
    parser.add_argument("--output", default="received_audio.wav")
    parser.add_argument("--seconds", type=float, default=0.0,
                        help="Recording duration; 0 means until Ctrl+C")
    return parser.parse_args()


def main():
    args = parse_args()
    port = args.port or find_stm32_port()

    if not port:
        print("No serial port found. Use --port COMx.", file=sys.stderr)
        return 1

    print(f"Opening {port} at {args.baud} baud")
    ser = serial.Serial(port, args.baud, timeout=0.1)
    buffer = bytearray()
    recorded_samples = []
    recorded_frame_ids = []
    valid_frames = 0
    duplicate_frames = 0
    bad_or_skipped_frames = 0
    previous_frame_id = None
    recorded_channels = None
    start_time = time.monotonic()

    try:
        print("Recording validated audio. Press Ctrl+C to stop.")
        while True:
            # A timed read avoids ser.in_waiting, which can fail when the
            # ST-LINK Virtual COM Port briefly re-enumerates after reset.
            chunk = ser.read(4096)
            if chunk:
                buffer.extend(chunk)

            while True:
                parsed = extract_frame(buffer)
                if parsed is None:
                    break

                frame_id, samples, channel_count = parsed
                if recorded_channels is None:
                    recorded_channels = channel_count
                elif channel_count != recorded_channels:
                    # Do not mix old four-channel packets with new mono
                    # beamformed packets if the board is reset mid-recording.
                    continue
                if previous_frame_id is not None:
                    delta = (frame_id - previous_frame_id) & 0xFFFF

                    if delta == 0:
                        duplicate_frames += 1

                    elif delta == 1:
                        pass  # Normal consecutive frame

                    elif delta < 0x8000:
                        bad_or_skipped_frames += delta - 1

                    else:
                        out_of_order_frames += 1
                previous_frame_id = frame_id
                recorded_samples.append(samples)
                recorded_frame_ids.append(frame_id)
                valid_frames += 1

                if valid_frames % 16 == 0:
                    print(f"Valid frames: {valid_frames}, last ID: {frame_id}")

            if args.seconds > 0 and time.monotonic() - start_time >= args.seconds:
                break

    except KeyboardInterrupt:
        print("\nStopping reception.")
    except SerialException as exc:
        print(f"\nSerial connection lost on {port}: {exc}", file=sys.stderr)
        print("Reconnect the receiver, confirm its current COM port, and retry.",
              file=sys.stderr)
        return 2
    finally:
        ser.close()

    if not recorded_samples:
        print("No valid audio frames received.", file=sys.stderr)
        return 1

    all_samples = np.concatenate(recorded_samples).astype("<i2", copy=False)

    elapsed = time.monotonic() - start_time

    measured_frame_rate = valid_frames / elapsed
    measured_sample_rate = measured_frame_rate * AUDIO_FRAME_SAMPLES

    print(f"Wall-clock recording time: {elapsed:.2f} s")
    print(f"Received frame rate: {measured_frame_rate:.2f} frames/s")
    print(f"Inferred audio sample rate: {measured_sample_rate:.1f} Hz")


    with wave.open(args.output, "wb") as wav_file:
        wav_file.setnchannels(recorded_channels)
        wav_file.setsampwidth(AUDIO_BYTES_PER_SAMPLE)
        wav_file.setframerate(SAMPLE_RATE)
        wav_file.writeframes(all_samples.tobytes())

    audio_frames = len(all_samples) // recorded_channels
    duration = audio_frames / SAMPLE_RATE
    print(f"Saved {args.output}")
    #print(f"Valid frames: {valid_frames}")
    print(f"Skipped frames: {bad_or_skipped_frames}")
    print(f"Audio duration: {duration:.2f} seconds")
    print(f"Duplicate frames: {duplicate_frames}")
    print(f"Duplicate percentage: {100 * duplicate_frames / valid_frames:.2f}%")
    print("\n========== FRAME IDs ==========")
    for i, fid in enumerate(recorded_frame_ids):
        print(f"Packet {i}: Frame ID = {fid}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
