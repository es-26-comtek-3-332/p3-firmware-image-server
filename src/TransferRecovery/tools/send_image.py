"""Resumable upload to the NUCLEO-F401RE over the ST-LINK virtual COM port."""
import argparse
import math
from pathlib import Path
import struct
import sys
import time

BLOCK = 512
BAUD = 115200
LIMIT = 124 * 1024
FLAG, ESC = 0x7e, 0x7d
BEGIN, DATA, RESTART = 1, 2, 3
PACKET_UNITS = 0x40
READY, COMPLETE = 0x80, 0x81
HEADER = struct.Struct("<BII")  # Command/status, image CRC, index/size/progress.
CRC = struct.Struct("<I")
REPLY_BYTES = HEADER.size + CRC.size
VERIFIED = "Complete. The board verified the image CRC-32/MPEG-2."
ERRORS = {
    0x82: "Another image is in progress. Resume it or use --restart to replace it.",
    0x83: "Offset mismatch.",
    0x84: "Board rejected the size or block.",
    0x85: "Flash operation failed. Check power and retry.",
    0x86: "The stored image failed CRC-32/MPEG-2 verification. Check the source and use --restart.",
}


def crc32_mpeg2(data):
    """F401 word order as used in the group's CRC Calculation section."""
    padded = data + bytes(-len(data) % 4)
    crc = 0xFFFFFFFF
    for (word,) in struct.iter_unpack("<I", padded):
        crc ^= word
        for _ in range(32):
            top = crc & 0x80000000
            crc = (crc << 1) & 0xFFFFFFFF
            if top:
                crc ^= 0x04C11DB7
    return crc


def encode(body):
    data = body + CRC.pack(crc32_mpeg2(body))
    escaped = data.replace(b"\x7d", b"\x7d\x5d").replace(b"\x7e", b"\x7d\x5e")
    return bytes([FLAG]) + escaped + bytes([FLAG])


class ContactClosed(Exception):
    def __init__(self, request_sent=False):
        self.request_sent = request_sent


def contact_windows(open_seconds, gap_seconds):
    """Yield the start and end of each pass on a fixed monotonic schedule."""
    if not all(math.isfinite(v) and v > 0 for v in (open_seconds, gap_seconds)):
        raise ValueError("contact and gap durations must be positive finite seconds")
    if open_seconds <= (REPLY_BYTES + 2) * 10 / BAUD:  # An empty request and two flags.
        raise ValueError("Contact window is too short to send the initial request.")
    origin = time.monotonic()
    period = open_seconds + gap_seconds
    number = 0
    while True:
        now = time.monotonic()
        number = max(number, int((now - origin) // period))
        start = origin + number * period
        end = start + open_seconds
        if now >= end:
            number += 1
            continue
        if now < start:
            print(f"Out of contact. Next window in {start - now:.1f} s.", flush=True)
            time.sleep(start - now)
            continue
        print(f"Contact window {number + 1} open.", flush=True)
        yield start, end
        print(f"Contact window {number + 1} closed.", flush=True)
        number += 1


def exchange(port, command, image_crc, value, data=b"", *, contact=None):
    request = encode(HEADER.pack(command, image_crc, value) + data)
    if contact:
        start, end = contact
        wire_time = len(request) * 10 / BAUD  # Start, 8 data bits, stop.
        if wire_time >= end - start:
            raise ValueError("This contact window is too short to transmit one frame at 115200 baud.")
        write_budget = end - time.monotonic() - wire_time
        if write_budget <= 0:
            raise ContactClosed()
        if port.write_timeout > write_budget:
            port.write_timeout = write_budget
    if port.write(request) != len(request):
        raise TimeoutError("incomplete serial write")
    deadline = time.monotonic() + 6
    if contact:
        deadline = min(deadline, end)
    frame = bytearray()
    collecting = escaped = False
    while (remaining := deadline - time.monotonic()) > 0:
        if contact and port.timeout > remaining:
            port.timeout = remaining
        incoming = port.read(1)
        if contact and time.monotonic() >= end:
            raise ContactClosed(request_sent=True)
        if not incoming:
            continue
        b = incoming[0]
        if b == FLAG:
            if collecting and not escaped and len(frame) == REPLY_BYTES:
                body = frame[:HEADER.size]
                status, echoed_crc, progress = HEADER.unpack(body)
                if echoed_crc == image_crc and crc32_mpeg2(body) == CRC.unpack_from(frame, HEADER.size)[0]:
                    return status, progress
            frame.clear()
            collecting, escaped = True, False
        elif collecting:
            if not escaped and b == ESC:
                escaped = True
                continue
            frame.append(b ^ 0x20 if escaped else b)
            escaped = False
            if len(frame) > REPLY_BYTES:
                collecting = False
    if contact and time.monotonic() >= end:
        raise ContactClosed(request_sent=True)
    raise TimeoutError("no valid CRC reply. Check the COM port and flash the CRC receiver")


def packet_count(reply, units, size):
    status, progress = reply
    if (status & PACKET_UNITS) != units:
        raise TimeoutError("unexpected reply type")
    status &= ~PACKET_UNITS
    if status not in (READY, COMPLETE):
        raise ValueError(ERRORS.get(status, "Unknown board response"))
    if not units:  # Byte-offset mode in the CRC protocol.
        if progress > size or (progress < size and progress % BLOCK) or (progress == size) != (status == COMPLETE):
            raise ValueError("Invalid byte offset returned by the board")
        progress = (progress + BLOCK - 1) // BLOCK
    total = (size + BLOCK - 1) // BLOCK
    if progress > total or (progress == total) != (status == COMPLETE):
        raise ValueError("Invalid packet count returned by the board")
    return progress


def send(port_name, image, restart, open_port, link_errors, stop_after=None, contact_window=None):
    image_crc = crc32_mpeg2(image)
    size = len(image)
    total = (size + BLOCK - 1) // BLOCK
    print(f"Image CRC-32/MPEG-2 0x{image_crc:08X}", flush=True)
    windows = contact_windows(*contact_window) if contact_window else None
    contact = next(windows) if windows else None
    while True:
        try:
            if contact and time.monotonic() >= contact[1]:
                raise ContactClosed()
            with open_port(port_name) as port:
                port.reset_input_buffer()
                command = RESTART if restart else BEGIN
                for units in (PACKET_UNITS, 0):
                    try:
                        reply = exchange(port, command | units, image_crc, size, contact=contact)
                    except ContactClosed as exc:
                        if exc.request_sent:
                            restart = False
                        raise
                    except link_errors:
                        restart = False  # The board may already have received RESTART.
                        raise
                    if reply[0] != 0x84 or not units:
                        break
                restart = False
                saved = packet_count(reply, units, size)
                print(f"Board has {saved}/{total} packets saved.", flush=True)
                if saved < total:
                    print(f"Starting with packet {saved + 1}.", flush=True)
                while saved < total:
                    offset = saved * BLOCK
                    if stop_after is not None and offset >= stop_after:
                        print(f"Test window closed after {saved} packets.")
                        return
                    block = image[offset:offset + BLOCK]
                    reply = exchange(port, DATA | units, image_crc, saved if units else offset, block,
                                     contact=contact)
                    if reply[0] == (0x83 | units):
                        raise TimeoutError("fragment position disagrees; asking the board where to resume")
                    next_count = packet_count(reply, units, size)
                    if next_count != saved + 1:
                        raise TimeoutError("unexpected packet count")
                    saved = next_count
                    print(f"Saved {saved}/{total} packets.", flush=True)
                print(VERIFIED)
                return
        except ContactClosed:
            contact = next(windows)
        except link_errors as exc:
            print(f"Link unavailable ({exc}). Retrying {port_name}.", flush=True)
            delay = min(1.0, max(0.0, contact[1] - time.monotonic())) if contact else 1.0
            time.sleep(delay)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True, help="ST-LINK virtual COM port, for example COM5")
    parser.add_argument("--restart", action="store_true", help="discard the current transfer and begin at zero")
    parser.add_argument("--contact-window", type=float, nargs=2, metavar=("OPEN_SECONDS", "GAP_SECONDS"),
                        help="simulate repeating satellite passes while the board stays powered")
    stop = parser.add_mutually_exclusive_group()
    stop.add_argument("--stop-after", type=int, help="end this test window after N saved bytes")
    stop.add_argument("--stop-after-packets", type=int, help="end this test window after N saved packets")
    parser.add_argument("image", type=Path)
    args = parser.parse_args()
    wheel = Path(__file__).with_name("vendor") / "pyserial-3.5-py2.py3-none-any.whl"
    if wheel.is_file():
        sys.path.insert(0, str(wheel))
    try:
        import serial
    except ImportError:
        parser.exit(2, "Install the serial driver for Python: python -m pip install pyserial\n")
    try:
        with args.image.open("rb") as stream:
            image = stream.read(LIMIT + 1)
        if not 0 < len(image) <= LIMIT:
            parser.error(f"image must be 1..{LIMIT} bytes")
        stop_after = args.stop_after
        if args.stop_after_packets is not None:
            stop_after = args.stop_after_packets * BLOCK
        if stop_after is not None and not 0 < stop_after < len(image):
            parser.error("choose a stop point after the start and before the end of the image")
        send(args.port, image, args.restart,
             lambda name: serial.Serial(name, BAUD, timeout=0.1, write_timeout=3),
             (serial.SerialException, TimeoutError), stop_after, args.contact_window)
    except (ValueError, OSError) as exc:
        parser.exit(1, f"{exc}\n")
    except KeyboardInterrupt:
        parser.exit(130, "\nStopped. Rerun the same command without --restart to resume.\n")


if __name__ == "__main__":
    main()
