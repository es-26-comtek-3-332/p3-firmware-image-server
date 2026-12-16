"""Supplementary AC-QR01 check. Run from src/TransferRecovery with python -B tests/check_ac_qr01.py.
Uses the existing Unicorn test harness and Debug ELF. No physical board or serial port is accessed.
"""
from pathlib import Path
import struct
import sys
import datetime

root = Path.cwd()
sys.path.insert(0, str(root / "tests"))
from test_recovery import A, B, BANK, PAYLOAD, Board, ELF, PowerCut, sender

def flash(board, addr, length):
    return bytes(board.cpu.mem_read(addr, length))

def send_block(board, data, crc, offset):
    part = data[offset:offset + sender.BLOCK]
    result = board.block(offset, part, crc)
    assert result == int(offset + len(part) == len(data)), (offset, result)

def stored(board, image):
    return any(flash(board, base + PAYLOAD, len(image)) == image for base in (A, B))

def main():
    if not __debug__:
        raise RuntimeError("Run without -O so that checks are enabled.")
    first = (root / "tools/led-controller.bin").read_bytes()
    second = (root / "tests/fixtures/FirmwareImageServer.bin").read_bytes()
    crc1 = sender.crc32_mpeg2(first)
    crc2 = sender.crc32_mpeg2(second)
    print("AC-QR01 supplementary ARM emulation run", datetime.datetime.now().astimezone().isoformat())
    print("Unicorn, simulated flash operations. No hardware reset was performed.")
    print("Previously completed image: tools/led-controller.bin, %d bytes, CRC 0x%08X" % (len(first), crc1))
    print("New upload: tests/fixtures/FirmwareImageServer.bin, %d bytes, CRC 0x%08X" % (len(second), crc2))
    loads = [seg for seg in ELF.iter_segments() if seg["p_type"] == "PT_LOAD" and seg["p_filesz"]]
    assert sum(seg["p_filesz"] for seg in loads) == len(second)
    for seg in loads:
        i = seg["p_paddr"] - 0x08000000
        assert second[i:i+seg["p_filesz"]] == seg.data()
    print("Debug ELF flash load bytes match the fixed Transfer Recovery binary.")
    b = Board()
    assert b.begin(first) == 0
    for pos in range(0, len(first), sender.BLOCK):
        send_block(b, first, crc1, pos)
    b = b.reset()
    assert b.begin(first) == 1 and stored(b, first)
    bank_a = flash(b, A, BANK)
    assert b.begin(second) == 0
    n = 8 * sender.BLOCK
    for pos in range(0, n, sender.BLOCK):
        send_block(b, second, crc2, pos)
    assert flash(b, A, BANK) == bank_a
    header = flash(b, B, 20)
    entries = flash(b, B + 64, 8 * 8)
    assert struct.unpack_from("<II", header, 4) == (len(second), crc2)
    for i in range(8):
        chunk = second[i*sender.BLOCK:(i+1)*sender.BLOCK]
        assert struct.unpack_from("<II", entries, 8*i) == (sender.crc32_mpeg2(chunk), i+1)
    print("Baseline: first image complete in sector 6. Eight fragments of the new upload committed in sector 7.")
    word = next(k for k in range(0, sender.BLOCK, 4) if second[n+k:n+k+2] != b"\xff\xff")
    for name, addr in [("Between fragments 8 and 9", None),
                       ("During data write for fragment 9", B+PAYLOAD+n+word),
                       ("During count write for fragment 9", B+64+8*8+4)]:
        print("\n" + name)
        x = Board(flash(b, A, BANK*2))
        if addr is not None:
            x.fault = ("write", addr)
            try:
                send_block(x, second, crc2, n)
            except PowerCut:
                print("Simulated cut after two bytes of a four-byte word at 0x%08X." % addr)
            else:
                raise AssertionError("Power cut not triggered")
        x = x.reset()
        assert x.call("Store_PacketsSaved") == 8 and x.call("Store_Offset") == n
        assert flash(x, B, 20) == header and flash(x, B + 64, 8 * 8) == entries
        assert flash(x, B + PAYLOAD, n) == second[:n]
        assert flash(x, A, BANK) == bank_a and stored(x, first)
        print("After reboot: 8 saved, 4096 bytes, header and eight checkpoints match. Previous image unchanged.")
        assert x.begin(second) == 0
        send_block(x, second, crc2, n)
        assert x.call("Store_PacketsSaved") == 9
        print("After fragment 9 is accepted: previous image still present byte-for-byte:", stored(x, first))
        print("Sector 6 now contains the first nine fragments of the new image:", flash(x,A+PAYLOAD,n+sender.BLOCK)==second[:n+sender.BLOCK])
        for pos in range(n+sender.BLOCK, len(second), sender.BLOCK):
            send_block(x, second, crc2, pos)
        x = x.reset()
        assert x.begin(second) == 1 and stored(x, second)
        print("After completion and another reset: new image matches all %d bytes." % len(second))
        print("Previous image still present byte-for-byte:", stored(x, first))
    print("\nPresence means raw image bytes in either sector, not availability through the active-image interface.")

if __name__ == "__main__":
    main()
