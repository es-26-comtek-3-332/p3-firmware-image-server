"""Test AC-FR09 on the USB-powered Nucleo running Transfer Recovery. Each test starts a fresh image transfer."""
import argparse
from datetime import datetime
from pathlib import Path
import re
import subprocess
import sys
from time import monotonic

# A separate copy of the Transfer Recovery firmware, independent of future builds.
DEFAULT_IMAGE = Path("tests/fixtures/FirmwareImageServer.bin")
REBOOT_AFTER = 8


def record(log, message):
    line = f"{datetime.now().astimezone().isoformat(timespec='milliseconds')}  {message}"
    print(line, flush=True)
    print(line, file=log, flush=True)


def send(project, port, log, image_path, expected_crc, *options):
    args = [sys.executable, "-u", "tools/send_image.py", "--port", port, *options,
            str(image_path)]
    record(log, subprocess.list2cmdline(args))
    lines = []
    start = end = None
    with subprocess.Popen(args, cwd=project, stdout=subprocess.PIPE,
                          stderr=subprocess.STDOUT, text=True) as process:
        for line in process.stdout:
            line = line.rstrip()
            if line == "Contact window 1 open.":
                start = monotonic()
            elif line == VERIFIED:
                end = monotonic()
            lines.append(line)
            record(log, line)
        if process.wait():
            raise RuntimeError("The sender exited with an error. See the run log.")
    check(f"Image CRC-32/MPEG-2 0x{expected_crc:08X}" in lines,
          "The sender's image CRC differs from the one calculated at the start of the test.")
    if start is not None and end is not None:
        record(log, f"Elapsed from first window to verification: {end - start:.3f} s (including gaps).")
    return lines


def check(condition, message):
    if not condition:
        raise RuntimeError(message)


def confirm_port(port, present, ports, log):
    instruction = (f"Reconnect the USB cable and wait for {port} to appear." if present else
                   "Unplug the board's only USB power cable and leave it unplugged.")
    while True:
        input(instruction + " Then press Enter here: ")
        if (port.upper() in ports()) == present:
            record(log, f"Operator confirmed USB step. Windows reports {port} "
                        + ("present." if present else "absent."))
            return
        print(f"Windows still reports {port} {'absent' if present else 'present'}.")


VERIFIED = "Complete. The board verified the image CRC-32/MPEG-2."


def verify_windows(lines, total):
    window = 0
    counts = []
    expected_next = None
    for line in lines:
        opened = re.fullmatch(r"Contact window (\d+) open\.", line)
        reported = re.fullmatch(r"Board has (\d+)/(\d+) packets saved\.", line)
        saved = re.fullmatch(r"Saved (\d+)/(\d+) packets\.", line)
        resumed = re.fullmatch(r"Starting with packet (\d+)\.", line)
        if reported or saved:
            count, denominator = map(int, (reported or saved).groups())
            check(denominator == total and count <= total, "Unexpected fragment count.")
        if opened:
            window = int(opened[1])
        elif reported:
            check(window > 0, "Board response outside a contact window.")
            counts.append((window, count))
            expected_next = count + 1 if count < total else None
        elif resumed:
            check(int(resumed[1]) == expected_next, "Unexpected resume position.")
            expected_next = None
    check(counts and counts[0][1] == 0, "A fresh transfer was not observed.")
    check(all(a[1] <= b[1] for a, b in zip(counts, counts[1:])), "Saved count went backwards.")
    check(any(w > counts[0][0] and 0 < c < total for w, c in counts),
          "No partial image was observed on a later pass.")
    check(f"Saved {total}/{total} packets." in lines or counts[-1][1] == total,
          f"No final count of {total}.")
    check(VERIFIED in lines, "Final image verification was not observed.")
    return window, counts


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="COM3")
    parser.add_argument("--project", type=Path,
                        default=Path(__file__).resolve().parents[1])
    parser.add_argument("--log-dir", type=Path, help="Parent folder for timestamped run logs.")
    parser.add_argument("--image", type=Path, default=DEFAULT_IMAGE,
                        help="Test payload relative to the project, or an absolute path.")
    parser.add_argument("--info", action="store_true", help="Show the test image details without opening a port.")
    args = parser.parse_args()
    project = args.project.resolve()
    image_path = (project / args.image).resolve()
    sys.path.insert(0, str(project / "tools"))
    from send_image import BLOCK, LIMIT, crc32_mpeg2
    with image_path.open("rb") as stream:
        image = stream.read(LIMIT + 1)
    check(BLOCK < len(image) <= LIMIT,
          f"Reboot recovery needs at least two fragments. Choose a file of {BLOCK + 1} to {LIMIT} bytes.")
    total = (len(image) + BLOCK - 1) // BLOCK
    final_size = len(image) - (total - 1) * BLOCK
    checkpoint = min(REBOOT_AFTER, total - 1)
    image_crc = crc32_mpeg2(image)
    sample = (f"Image: {image_path.name}, {len(image)} bytes, {total} fragments "
              f"({BLOCK} bytes each, final fragment {final_size} bytes), CRC-32/MPEG-2 0x{image_crc:08X}")
    print(sample)
    print(f"Test 1 will stop after fragment {checkpoint} and resume at fragment {checkpoint + 1}.")
    if args.info:
        return
    sys.path.insert(0, str(project / "tools/vendor/pyserial-3.5-py2.py3-none-any.whl"))
    from serial.tools import list_ports
    def ports():
        return {p.device.upper() for p in list_ports.comports()}
    check(args.port.upper() in ports(), f"Connect the Nucleo. Windows cannot see {args.port}.")
    print("Flash the CRC-32 receiver first and close other serial monitors.")
    print("Both tests use --restart to replace the saved transfer in the storage area.")
    input("With USB as the board's only power source, press Enter to begin, or Ctrl+C to exit: ")
    folder = (args.log_dir or project / "runs") / datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    folder.mkdir(parents=True)
    print(f"Saving evidence in {folder}")
    with (folder / "test-1-reboot.txt").open("x", encoding="utf-8") as log:
        record(log, sample)
        first = send(project, args.port, log, image_path, image_crc,
                     "--restart", "--stop-after-packets", str(checkpoint))
        check(f"Board has 0/{total} packets saved." in first
              and f"Saved {checkpoint}/{total} packets." in first
              and f"Test window closed after {checkpoint} packets." in first,
              f"The board did not start at zero and reach fragment {checkpoint}.")
        confirm_port(args.port, False, ports, log)
        confirm_port(args.port, True, ports, log)
        final = send(project, args.port, log, image_path, image_crc)
        check(f"Board has {checkpoint}/{total} packets saved." in final
              and f"Starting with packet {checkpoint + 1}." in final
              and f"Saved {total}/{total} packets." in final and VERIFIED in final,
              f"Expected recovery at fragment {checkpoint + 1} and a verified image.")
        record(log, f"PASS: resumed at fragment {checkpoint + 1} after power loss and verified all {total} fragments.")
    with (folder / "test-2-windows.txt").open("x", encoding="utf-8") as log:
        record(log, sample)
        record(log, "Keep USB connected. Starting powered contact windows (0.25 s open, 10 s gap).")
        lines = send(project, args.port, log, image_path, image_crc,
                     "--restart", "--contact-window", "0.25", "10")
        last, counts = verify_windows(lines, total)
        record(log, "Board counts at handshake (window, saved): " + str(counts))
        record(log, f"PASS: verified the complete image in window {last}.")
    print(f"Both tests passed. Logs saved in {folder}")


if __name__ == "__main__":
    try:
        main()
    except (OSError, RuntimeError, EOFError, ImportError) as error:
        sys.exit(str(error))
    except KeyboardInterrupt:
        sys.exit("Stopped by operator. Any recorded lines are retained.")
