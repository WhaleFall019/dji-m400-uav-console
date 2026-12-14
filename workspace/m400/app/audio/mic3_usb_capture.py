#!/usr/bin/env python3
"""Capture a short sample from the DJI Mic 3 UAC2 receiver with libusb."""

import argparse
import array
import ctypes as c
import math
import os
import signal
import struct
import sys
import time
from pathlib import Path


USB_CHANNELS = {(0x2CA3, 0x4015): 2, (0x2CA3, 0x4115): 4}
CONTROL_INTERFACE = 0
STREAM_INTERFACE = 1
STREAM_ALTERNATE = 1
CAPTURE_ENDPOINT = 0x83
CLOCK_ID = 1
RATE = 48000
PACKETS = 16


class IsoPacket(c.Structure):
    _fields_ = [("length", c.c_uint), ("actual_length", c.c_uint), ("status", c.c_int)]


class Transfer(c.Structure):
    pass


TransferPtr = c.POINTER(Transfer)
Callback = c.CFUNCTYPE(None, TransferPtr)
Transfer._fields_ = [
    ("dev_handle", c.c_void_p), ("flags", c.c_ubyte), ("endpoint", c.c_ubyte),
    ("type", c.c_ubyte), ("timeout", c.c_uint), ("status", c.c_int),
    ("length", c.c_int), ("actual_length", c.c_int), ("callback", Callback),
    ("user_data", c.c_void_p), ("buffer", c.c_void_p), ("num_iso_packets", c.c_int),
    ("iso_packet_desc", IsoPacket * 0),
]


class Timeval(c.Structure):
    _fields_ = [("seconds", c.c_long), ("microseconds", c.c_long)]


def libusb():
    usb = c.CDLL("libusb-1.0.so.0")
    void = c.c_void_p
    integer = c.c_int
    signatures = {
        "init": (integer, c.POINTER(void)),
        "exit": (None, void),
        "wrap_sys_device": (integer, void, c.c_ssize_t, c.POINTER(void)),
        "get_device": (void, void),
        "get_device_descriptor": (integer, void, void),
        "close": (None, void),
        "claim_interface": (integer, void, integer),
        "release_interface": (integer, void, integer),
        "set_interface_alt_setting": (integer, void, integer, integer),
        "control_transfer": (integer, void, c.c_ubyte, c.c_ubyte, c.c_uint16, c.c_uint16,
                             void, c.c_uint16, c.c_uint),
        "alloc_transfer": (TransferPtr, integer),
        "submit_transfer": (integer, TransferPtr),
        "cancel_transfer": (integer, TransferPtr),
        "free_transfer": (None, TransferPtr),
        "handle_events_timeout_completed": (integer, void, c.POINTER(Timeval), c.POINTER(integer)),
        "error_name": (c.c_char_p, integer),
    }
    for name, (result, *arguments) in signatures.items():
        func = getattr(usb, "libusb_" + name)
        func.restype, func.argtypes = result, arguments
    return usb


def check(usb, result, action):
    if result < 0:
        raise OSError(f"{action}: {usb.libusb_error_name(result).decode()}")
    return result


def capture_stream(usb, context, handle, seconds=None, sink=None, channels=2):
    """Use a queue of ISO transfers to keep the capture endpoint supplied."""
    frame_bytes = channels * 3
    packet_bytes = (RATE // 1000) * frame_bytes
    goal = seconds * RATE * frame_bytes if seconds is not None else None
    output = bytearray()
    transfers = []
    in_flight = {}
    finished = {}
    sequence = 0
    next_expected = 0
    failure = None
    stopping = False
    timeout = Timeval(0, 100000)

    def capturing():
        return goal is None or len(output) < goal

    def submit(pointer):
        nonlocal sequence
        check(usb, usb.libusb_submit_transfer(pointer), "Submit USB audio transfer")
        in_flight[c.addressof(pointer.contents)] = sequence
        sequence += 1

    @Callback
    def complete(pointer):
        nonlocal next_expected, failure
        transfer = pointer.contents
        index = in_flight.pop(c.addressof(transfer))
        if stopping or failure or not capturing():
            return
        try:
            if transfer.status != 0:
                raise OSError(f"Isochronous USB transfer returned status {transfer.status}")
            descriptors = (IsoPacket * PACKETS).from_address(
                c.addressof(transfer) + Transfer.iso_packet_desc.offset
            )
            batch = bytearray()
            for number, packet in enumerate(descriptors):
                size = packet.actual_length
                if packet.status != 0 or size > packet_bytes or size % frame_bytes:
                    raise OSError(f"Invalid USB audio packet (status {packet.status}, {size} bytes)")
                batch.extend(c.string_at(transfer.buffer + number * packet_bytes, size))
            finished[index] = batch
            while next_expected in finished:
                output.extend(finished.pop(next_expected))
                next_expected += 1
            if capturing():
                submit(pointer)
        except Exception as error:
            failure = error

    def read_events():
        result = usb.libusb_handle_events_timeout_completed(context, c.byref(timeout), None)
        if result != -10:  # LIBUSB_ERROR_INTERRUPTED
            check(usb, result, "Read USB audio events")

    try:
        for _ in range(8):
            pointer = usb.libusb_alloc_transfer(PACKETS)
            if not pointer:
                raise MemoryError("Could not allocate a libusb transfer")
            buffer = c.create_string_buffer(packet_bytes * PACKETS)
            transfers.append((pointer, buffer))
            transfer = pointer.contents
            transfer.dev_handle = handle
            transfer.endpoint = CAPTURE_ENDPOINT
            transfer.type = 1  # LIBUSB_TRANSFER_TYPE_ISOCHRONOUS
            transfer.timeout = 2500
            transfer.length = len(buffer)
            transfer.buffer = c.addressof(buffer)
            transfer.callback = complete
            transfer.num_iso_packets = PACKETS
            packets = (IsoPacket * PACKETS).from_address(
                c.addressof(transfer) + Transfer.iso_packet_desc.offset
            )
            for packet in packets:
                packet.length = packet_bytes
            submit(pointer)
        deadline = time.monotonic() + (seconds or 0) + 6
        while capturing() and not failure and time.monotonic() < deadline:
            read_events()
            if sink is not None and output:
                sink(output)
                output.clear()
                deadline = time.monotonic() + 6
        if failure:
            raise failure
        if goal is None:
            raise OSError("DJI Mic 3 stopped sending USB audio")
        if len(output) < goal:
            raise OSError(f"USB capture yielded only {len(output) / (RATE * frame_bytes):.3f} seconds")
        return bytes(output[:goal])
    finally:
        stopping = True
        for pointer, _ in transfers:
            if c.addressof(pointer.contents) in in_flight:
                usb.libusb_cancel_transfer(pointer)
        deadline = time.monotonic() + 4
        while in_flight and time.monotonic() < deadline:
            usb.libusb_handle_events_timeout_completed(context, c.byref(timeout), None)
        if in_flight:
            # Leave live transfer buffers to process teardown.
            print("USB audio transfers did not cancel cleanly.", file=sys.stderr, flush=True)
            os._exit(1)
        for pointer, _ in transfers:
            usb.libusb_free_transfer(pointer)


def record(device, seconds=None, sink=None):
    """Return (interleaved PCM24, channels); streaming sinks receive both."""
    usb = libusb()
    fd = os.open(device, os.O_RDWR)
    context = c.c_void_p()
    handle = c.c_void_p()
    try:
        check(usb, usb.libusb_init(c.byref(context)), "Initialize libusb")
        check(usb, usb.libusb_wrap_sys_device(context, fd, c.byref(handle)), "Open Mic 3 USB handle")
        descriptor = c.create_string_buffer(18)
        check(usb, usb.libusb_get_device_descriptor(usb.libusb_get_device(handle), descriptor),
              "Read USB device descriptor")
        ids = struct.unpack_from("<HH", descriptor.raw, 8)
        channels = USB_CHANNELS.get(ids)
        if channels is None:
            raise ValueError(f"{device} is USB {ids[0]:04x}:{ids[1]:04x}, expected 2ca3:4015 or 2ca3:4115")
        check(usb, usb.libusb_claim_interface(handle, CONTROL_INTERFACE), "Claim USB audio control")
        try:
            clock = c.create_string_buffer(4)
            length = check(usb, usb.libusb_control_transfer(
                handle, 0xA1, 0x01, 0x0100, (CLOCK_ID << 8) | CONTROL_INTERFACE, clock, 4, 1000
            ), "Read UAC2 sample clock")
            rate, = struct.unpack("<I", clock.raw)
            if length != 4 or rate != RATE:
                raise ValueError(f"Mic 3 sample clock reported {rate} Hz, expected {RATE} Hz")
        finally:
            usb.libusb_release_interface(handle, CONTROL_INTERFACE)
        check(usb, usb.libusb_claim_interface(handle, STREAM_INTERFACE), "Claim USB audio input")
        try:
            check(usb, usb.libusb_set_interface_alt_setting(handle, STREAM_INTERFACE, STREAM_ALTERNATE),
                  "Start USB audio input")
            if seconds is not None:
                print(f"正在录音，请说话。采集 {seconds} 秒。", flush=True)
            consumer = (lambda block: sink(block, channels)) if sink is not None else None
            raw = capture_stream(usb, context, handle, seconds, consumer, channels)
            return raw, channels
        finally:
            usb.libusb_set_interface_alt_setting(handle, STREAM_INTERFACE, 0)
            usb.libusb_release_interface(handle, STREAM_INTERFACE)
    finally:
        if handle:
            usb.libusb_close(handle)
        if context:
            usb.libusb_exit(context)
        os.close(fd)


def audio_samples(raw, channel, channels=2):
    """Convert complete interleaved PCM24 frames into mono float32 LE."""
    if channels not in (2, 4):
        raise ValueError("Mic 3 input must have two or four channels")
    frame_bytes = channels * 3
    if len(raw) % frame_bytes:
        raise ValueError("Mic 3 audio contains an incomplete PCM frame")
    selected = None
    if channel != "mix":
        selected = {"left": 0, "right": 1, "1": 0, "2": 1, "3": 2, "4": 3}.get(channel)
        if selected is None or selected >= channels:
            raise ValueError(f"Audio channel {channel!r} is unavailable in {channels}-channel mode")
    samples = array.array("f")
    energy = [0.0] * channels
    for offset in range(0, len(raw), frame_bytes):
        values = [int.from_bytes(raw[start:start + 3], "little", signed=True) / 8388608
                  for start in range(offset, offset + frame_bytes, 3)]
        for index, value in enumerate(values):
            energy[index] += value * value
        samples.append(sum(values) / channels if selected is None else values[selected])
    rms = tuple(math.sqrt(value / len(samples)) if samples else 0.0 for value in energy)
    if sys.byteorder != "little":
        samples.byteswap()
    return samples, rms


def wav_data(raw, channel, channels=2):
    samples, rms = audio_samples(raw, channel, channels)
    count = len(samples)
    body = (
        struct.pack("<4sIHHIIHH", b"fmt ", 16, 3, 1, RATE, RATE * 4, 4, 32)
        + struct.pack("<4sII", b"fact", 4, count)
        + struct.pack("<4sI", b"data", count * 4)
    )
    return struct.pack("<4sI4s", b"RIFF", 4 + len(body) + count * 4, b"WAVE") + body + samples.tobytes(), rms


def stream(device, channel):
    sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
    from diagnostics.trace import event
    session=os.environ.get('UAV_AUDIO_SESSION','')
    total_samples=0
    last_log_ns=0
    def stop(_signal, _frame):
        raise KeyboardInterrupt

    def write(raw, channels):
        nonlocal total_samples,last_log_ns
        samples, _ = audio_samples(raw, channel, channels)
        sys.stdout.buffer.write(samples.tobytes())
        sys.stdout.buffer.flush()
        total_samples+=len(samples)
        now=time.monotonic_ns()
        if now-last_log_ns>=1000000000:
            event('audio.usb_delivery',trace_id=session,audio_session_id=session,
                  at_ns=now,through_sample_index=total_samples,block_samples=len(samples),
                  sample_rate=RATE,node=str(device),clock='usb_transfer_completion')
            last_log_ns=now

    signal.signal(signal.SIGTERM, stop)
    try:
        record(device, sink=write)
    except (KeyboardInterrupt, BrokenPipeError):
        pass


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", required=True, help="Mic 3 node under /dev/bus/usb")
    parser.add_argument("--duration", type=int, choices=range(1, 31), default=7, metavar="SECONDS")
    parser.add_argument("--channel", choices=("mix", "left", "right", "1", "2", "3", "4"), default="mix")
    parser.add_argument("--stream", action="store_true", help="Write raw mono float32 LE to stdout")
    parser.add_argument("output", nargs="?", type=Path, help="Output mono float32 WAV")
    args = parser.parse_args()
    if args.stream == (args.output is not None):
        parser.error("specify either --stream or a WAV output path")
    if args.output is not None and args.output.exists():
        parser.error(f"Output already exists: {args.output}")
    try:
        if args.stream:
            stream(args.device, args.channel)
            return
        raw, channels = record(args.device, args.duration)
        wav, rms = wav_data(raw, args.channel, channels)
        with args.output.open("xb") as out:
            out.write(wav)
    except (OSError, AttributeError, ValueError) as error:
        parser.exit(1, f"{error}\n")
    levels = " ".join(f"CH{index + 1}={value:.5f}" for index, value in enumerate(rms))
    print(f"{args.output}: {args.duration} s, {RATE} Hz, mono float32; USB {channels} channels; RMS {levels}")


if __name__ == "__main__":
    main()
