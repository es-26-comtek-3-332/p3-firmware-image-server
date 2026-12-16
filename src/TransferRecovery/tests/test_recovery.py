"""Exercise the actual built ARM receiver with simulated flash, power and UART."""
import io
from pathlib import Path
import struct
import sys
import unittest
from collections import deque
from contextlib import redirect_stdout
from unittest.mock import patch

from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS, UC_HOOK_CODE
from unicorn.arm_const import (UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2,
                               UC_ARM_REG_R3, UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_SP)

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import send_image as sender
import run_hardware_tests as runner

A, B, BANK, PAYLOAD = 0x08040000, 0x08060000, 128 * 1024, 4096
INPUT, RETURN = 0x20010100, 0x20011000
REGS = [UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3]
ELF = ELFFile(io.BytesIO((ROOT / "build/Debug/FirmwareImageServer.elf").read_bytes()))
SYMS = {s.name: s["st_value"] for s in ELF.get_section_by_name(".symtab").iter_symbols()}
IMAGE = bytes(range(256)) * 4 + b"\x7e\x7dshort final block"
ID = sender.crc32_mpeg2(IMAGE)
SEAL_OFFSET = 16  # generation, size, image CRC, header CRC, seal


class CrcPeripheral:
    """Emulate the CRC registers and the RCC clock gate on the same MMIO page."""
    def __init__(self):
        self.enable = 0
        self.crc = 0

    def read(self, cpu, offset, size, _):
        assert size == 4
        if offset == 0x830:  # RCC_AHB1ENR
            return self.enable
        assert offset == 0 and self.enable & (1 << 12)
        return self.crc

    def write(self, cpu, offset, size, word, _):
        assert size == 4
        if offset == 0x830:
            self.enable = word
            return
        assert self.enable & (1 << 12)
        if offset == 8:  # CRC_CR
            assert word == 1
            self.crc = 0xFFFFFFFF
            return
        assert offset == 0  # CRC_DR, MSB first
        for bit in range(31, -1, -1):
            feedback = (self.crc >> 31) ^ ((word >> bit) & 1)
            self.crc = (self.crc << 1) & 0xFFFFFFFF
            if feedback:
                self.crc ^= 0x04C11DB7


class PowerCut(Exception):
    pass


class Board:
    def __init__(self, flash=None):
        self.cpu = u = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        u.mem_map(0x08000000, 512 * 1024)
        u.mem_map(0x20000000, 96 * 1024)
        crc = CrcPeripheral()
        u.mmio_map(0x40023000, 4096, crc.read, None, crc.write, None)
        for seg in ELF.iter_segments():
            if seg["p_type"] == "PT_LOAD" and seg["p_filesz"]:
                # All firmware flash loads must fit below sector 6.
                assert seg["p_paddr"] + seg["p_filesz"] <= A
                u.mem_write(seg["p_vaddr"], seg.data())
        u.mem_write(A, flash if flash is not None else b"\xff" * (2 * BANK))
        self.fault = None
        self.rx, self.tx = deque(), deque()
        for name, hook in [("Nv_Write", self.write), ("Nv_Erase", self.erase),
                           ("HAL_UART_Receive", self.receive), ("HAL_UART_Transmit", self.transmit),
                           ("HAL_GPIO_WritePin", lambda *_: 0)]:
            pc = SYMS[name] & ~1
            def dispatch(cpu, addr, size, _, callback=hook):
                result = callback(*(cpu.reg_read(reg) for reg in REGS[:3]))
                cpu.reg_write(UC_ARM_REG_R0, result)
                cpu.reg_write(UC_ARM_REG_PC, cpu.reg_read(UC_ARM_REG_LR))
            u.hook_add(UC_HOOK_CODE, dispatch, begin=pc, end=pc)
        self.call("Store_Mount")

    def call(self, name, *args):
        for reg, value in zip(REGS, args):
            self.cpu.reg_write(reg, value)
        self.cpu.reg_write(UC_ARM_REG_SP, 0x20018000)
        self.cpu.reg_write(UC_ARM_REG_LR, RETURN | 1)
        # A Debug build checks the entire 124 KiB image on the final block.
        self.cpu.emu_start(SYMS[name] | 1, RETURN, count=250_000_000)
        assert self.cpu.reg_read(UC_ARM_REG_PC) == RETURN
        return self.cpu.reg_read(UC_ARM_REG_R0)

    def reset(self):
        return Board(bytes(self.cpu.mem_read(A, 2 * BANK)))

    def erase(self, bank, *_):
        assert bank in (A, B)
        if self.fault == ("erase", bank):
            self.cpu.mem_write(bank + 128, b"\xff" * (BANK // 2))
            raise PowerCut
        self.cpu.mem_write(bank, b"\xff" * BANK)
        return 1

    def write(self, dest, src, n):
        assert dest % 4 == 0 and A <= dest < B + BANK and dest + n <= B + BANK
        data = bytes(self.cpu.mem_read(src, n))
        for i in range(0, n, 4):
            word = data[i:i+4].ljust(4, b"\xff")
            assert bytes(self.cpu.mem_read(dest+i, 4)) == b"\xff" * 4
            if self.fault == ("write", dest+i):
                self.cpu.mem_write(dest+i, word[:2])  # torn program word
                raise PowerCut
            self.cpu.mem_write(dest+i, word)
        return 1

    def begin(self, data=IMAGE, restart=False):
        return self.call("Store_Begin", sender.crc32_mpeg2(data), len(data), restart)

    def block(self, pos, data=None, image_crc=ID):
        data = IMAGE[pos:pos+512] if data is None else data
        self.cpu.mem_write(INPUT, data)
        return self.call("Store_Write", image_crc, pos, INPUT, len(data))

    def receive(self, port, dest, n):
        assert n == 1
        if not self.rx:
            return 3  # HAL_TIMEOUT during an idle serial poll.
        self.cpu.mem_write(dest, bytes([self.rx.popleft()]))
        return 0

    def transmit(self, port, src, n):
        self.tx.extend(self.cpu.mem_read(src, n))
        return 0


class SerialLink:
    def __init__(self, board):
        self.board = board

    def __enter__(self): return self
    def __exit__(self, *exc): pass
    def reset_input_buffer(self): self.board.tx.clear()

    def write(self, buf):
        self.board.rx.extend(buf)
        while self.board.rx:
            self.board.call("Receiver_Poll", 0)
        return len(buf)

    def read(self, n):
        assert n == 1
        return bytes([self.board.tx.popleft()]) if self.board.tx else b""


class RecoveryTests(unittest.TestCase):
    def setUp(self):
        self.b = Board()
        self.assertEqual(self.b.begin(), 0)
        self.assertEqual(self.b.block(0), 0)

    def finish(self, b):
        self.assertEqual(b.begin(), 0)
        self.assertEqual(b.call("Store_PacketsSaved"), 1)
        self.assertEqual(b.call("Store_Offset"), 512)
        self.assertEqual(b.block(512), 0)
        self.assertEqual(b.block(1024), 1)
        self.assertEqual(b.reset().begin(), 1)
        self.assertEqual(b.reset().call("Store_PacketsSaved"), 3)
        self.assertTrue(any(bytes(b.cpu.mem_read(base + PAYLOAD, len(IMAGE))) == IMAGE
                            for base in (A, B)))

    def test_group_crc_word_order_padding_and_sample(self):
        sample = (ROOT / runner.DEFAULT_IMAGE).read_bytes()
        for data, expected in [(b"", 0xFFFFFFFF), (b"1", 0x17F7AD5C), (b"12", 0x87F79E66),
                               (b"123", 0xA301337F), (b"1234", 0xC2091428),
                               (b"123456789", 0xAFF19057), (sample, 0xCA9F69AA)]:
            with self.subTest(length=len(data)):
                self.assertEqual(sender.crc32_mpeg2(data), expected)
                # The frame payload is unaligned, and padding must not come from flash.
                ptr = 0x20001001
                self.b.cpu.mem_write(ptr, data + bytes([0xFF] * 4))
                self.assertEqual(self.b.call("Recovery_Crc32", ptr, len(data)), expected)

    def test_reject_incompatible_metadata_and_invalid_saved_data(self):
        b = self.b.reset()
        b.cpu.mem_write(A + SEAL_OFFSET, struct.pack("<I", 0x46523130))
        self.assertEqual(b.reset().call("Store_PacketsSaved"), 0)
        b = self.b.reset()
        b.cpu.mem_write(A + PAYLOAD + 7, b"\x00")
        self.assertEqual(b.reset().call("Store_PacketsSaved"), 0)
        b = self.b.reset()
        b.cpu.mem_write(A + 64 + 4, struct.pack("<I", 0x43484B31))
        self.assertEqual(b.reset().call("Store_PacketsSaved"), 0)

    def test_same_size_wrong_image_is_rejected(self):
        other = b"x" + IMAGE[1:]
        self.assertEqual(self.b.begin(other), 2)
        self.assertEqual(self.b.block(512, other[512:1024], sender.crc32_mpeg2(other)), 2)
        self.assertEqual(self.b.reset().call("Store_PacketsSaved"), 1)

    def test_duplicates_conflicts_and_image_crc(self):
        b = self.b.reset()
        self.assertEqual(b.block(0), 0)  # previous ACK lost
        self.assertEqual(b.begin(b"different"), 2)
        self.assertEqual(b.block(1024), 3)
        self.assertEqual(b.block(512), 0)
        self.assertEqual(b.block(1024, bytes(len(IMAGE)-1024)), 6)
        b = b.reset()
        self.assertEqual(b.call("Store_Offset"), 1024)
        self.assertEqual(b.block(1024), 1)
        self.assertEqual(b.begin(b"second"), 0)
        self.assertEqual(b.block(0, b"second", sender.crc32_mpeg2(b"second")), 1)
        self.assertEqual(b.reset().begin(b"second"), 1)

    def test_torn_blocks_and_ack_boundary(self):
        for addr in [A+PAYLOAD+512, A+PAYLOAD+512+224, A+PAYLOAD+1020, A+72, A+76]:
            with self.subTest(addr=hex(addr)):
                b = self.b.reset()
                b.fault = ("write", addr)
                with self.assertRaises(PowerCut): b.block(512)
                self.finish(b.reset())

    def test_power_loss_during_repair(self):
        self.b.fault = ("write", A+PAYLOAD+520)
        with self.assertRaises(PowerCut): self.b.block(512)
        for op in [("erase", B), ("write", B+PAYLOAD+32),
                   ("write", B+64), ("write", B), ("write", B+SEAL_OFFSET)]:
            with self.subTest(op=op):
                b = self.b.reset()
                b.fault = op
                with self.assertRaises(PowerCut): b.block(512)
                self.finish(b.reset())

    def test_interrupted_replacement(self):
        for op in [("erase", B), ("write", B+8), ("write", B+SEAL_OFFSET)]:
            b = self.b.reset()
            b.fault = op
            with self.assertRaises(PowerCut): b.begin(b"second", True)
            self.finish(b.reset())

    def test_sizes_and_last_bytes(self):
        b = self.b
        self.assertEqual(b.begin(b"", True), 4)
        self.assertEqual(b.begin(bytes(sender.LIMIT + 1), True), 4)
        for data in [b"\xff", bytes(range(256)) * (sender.LIMIT // 256)]:
            image_crc = sender.crc32_mpeg2(data)
            self.assertEqual(b.begin(data, True), 0)
            for pos in range(0, len(data), 512):
                result = b.block(pos, data[pos:pos+512], image_crc)
                self.assertEqual(result, int(pos + 512 >= len(data)))
            self.assertEqual(b.reset().begin(data), 1)

    def test_sender_recovers_lost_ack_and_reset(self):
        boards = [Board()]
        class DroppedAck(SerialLink):
            def read(self, n):
                if self.board.call("Store_Offset") == 512:
                    raise TimeoutError("simulated lost link after flash commit")
                return super().read(n)
        attempts = []
        def reconnect(_):
            attempts.append(1)
            if len(attempts) == 1:
                return DroppedAck(boards[0])
            self.assertEqual(len(attempts), 2)
            boards.append(boards[0].reset())
            return SerialLink(boards[-1])
        sender.send("test", IMAGE, False, reconnect, (TimeoutError,))
        self.assertEqual(len(attempts), 2)
        self.assertEqual(bytes(boards[-1].cpu.mem_read(A+PAYLOAD, len(IMAGE))), IMAGE)

    def test_wire_layout_and_checked_reply(self):
        frame = sender.encode(sender.HEADER.pack(sender.BEGIN | sender.PACKET_UNITS,
                                                 ID, len(IMAGE)))
        self.assertEqual(sender.HEADER.size, 9)
        self.assertEqual(sender.REPLY_BYTES, 13)
        self.assertEqual(len(sender.encode(bytes(9))), 15)
        status = sender.READY | sender.PACKET_UNITS
        class MixedReplies(SerialLink):
            def write(self, buf):
                self_test.assertEqual(buf, frame)
                # First send a valid frame for a different file, then a broken CRC.
                self.board.tx.extend(sender.encode(struct.pack("<BII", status, ID ^ 1, 2)))
                bad = bytearray(sender.encode(struct.pack("<BII", status, ID, 2)))
                bad[1] ^= 1
                self.board.tx.extend(bad)
                return super().write(buf)
        self_test = self
        self.assertEqual(sender.exchange(MixedReplies(self.b), sender.BEGIN | sender.PACKET_UNITS,
                                         ID, len(IMAGE)), (status, 1))

    def test_wire_and_sender_across_contact_windows(self):
        b = Board()
        link = SerialLink(b)
        # Half a frame and one damaged frame must not advance the transfer.
        bad = bytearray(sender.encode(struct.pack("<BII", 1, ID, len(IMAGE))))
        link.write(bad[:7])
        bad[3] ^= 4
        link.write(bad)
        self.assertFalse(b.tx)
        sender.send("test", IMAGE, False, lambda _: link, (TimeoutError,), stop_after=512)
        self.assertEqual(b.call("Store_Offset"), 512)
        b = b.reset()
        sender.send("test", IMAGE, False, lambda _: SerialLink(b), (TimeoutError,))
        self.assertEqual(b.call("Store_Offset"), len(IMAGE))
        self.assertEqual(bytes(b.cpu.mem_read(A+PAYLOAD, len(IMAGE))), IMAGE)

    def test_one_image_across_three_independent_sessions(self):
        image = (ROOT / runner.DEFAULT_IMAGE).read_bytes()
        total = (len(image) + sender.BLOCK - 1) // sender.BLOCK
        image_crc = sender.crc32_mpeg2(image)
        def fragment(number):
            index = number - 1
            data = image[index * sender.BLOCK:(index + 1) * sender.BLOCK]
            return sender.encode(struct.pack("<BII", sender.DATA | sender.PACKET_UNITS,
                                             image_crc, index) + data)

        class EndOfPass(Exception):
            pass

        on_wire = {fragment(number): number for number in range(1, total + 1)}

        class PassLink(SerialLink):
            def __init__(self, board, cut_at=None, length=None):
                super().__init__(board)
                self.cut_at = cut_at
                self.length = length
                self.sent = []

            def write(self, buf):
                number = on_wire.get(buf)
                if number is not None:
                    self.sent.append(number)
                    if number == self.cut_at:
                        super().write(buf[:self.length])
                        raise EndOfPass
                return super().write(buf)

        # Cover both a truncated payload and a missing final delimiter.
        for cut in (180, -1):
            with self.subTest(cut=cut):
                board = Board()
                output = io.StringIO()
                with redirect_stdout(output):
                    first = PassLink(board, 5, cut)
                    with self.assertRaises(EndOfPass):
                        sender.send("test", image, False, lambda _: first, (TimeoutError,))
                    board.call("Receiver_Poll", 0)  # Link goes idle, board stays powered.
                    self.assertEqual(board.call("Store_PacketsSaved"), 4)
                    self.assertEqual(bytes(board.cpu.mem_read(A + PAYLOAD, 4 * sender.BLOCK)),
                                     image[:4 * sender.BLOCK])
                    second = PassLink(board, 9)  # The complete frame arrives but its ACK is lost.
                    with self.assertRaises(EndOfPass):
                        sender.send("test", image, False, lambda _: second, (TimeoutError,))
                    self.assertEqual(board.call("Store_PacketsSaved"), 9)
                    board = board.reset()
                    third = PassLink(board)
                    sender.send("test", image, False, lambda _: third, (TimeoutError,))
                self.assertEqual(first.sent, list(range(1, 6)))
                self.assertEqual(second.sent, list(range(5, 10)))
                self.assertEqual(third.sent, list(range(10, total + 1)))
                for count in (0, 4, 9):
                    self.assertIn(f"Board has {count}/{total} packets saved.\nStarting with packet {count + 1}.",
                                  output.getvalue())
                self.assertIn("Complete. The board verified the image CRC-32/MPEG-2.", output.getvalue())
                self.assertEqual(board.call("Store_PacketsSaved"), total)
                self.assertEqual(bytes(board.cpu.mem_read(A + PAYLOAD, len(image))), image)

    def test_live_reconnect_reads_flash_checkpoint(self):
        # Simulate a missing commit word while RAM still says one packet is saved.
        b = self.b
        b.cpu.mem_write(A + 64 + 4, b"\xff" * 4)
        self.assertEqual(b.call("Store_PacketsSaved"), 1)
        link = SerialLink(b)
        units = sender.PACKET_UNITS
        self.assertEqual(sender.exchange(link, sender.BEGIN | units, ID, len(IMAGE)),
                         (sender.READY | units, 0))
        self.assertEqual(b.block(0), 0)
        self.finish(b)

    def test_sender_resynchronizes_after_wrong_fragment(self):
        b = self.b
        units = sender.PACKET_UNITS
        wire_command = struct.pack("<BI", sender.DATA | units, ID)
        expected = sender.encode(wire_command + struct.pack("<I", 1) + IMAGE[512:1024])
        out_of_order = sender.encode(wire_command + struct.pack("<I", 2) + IMAGE[1024:])
        class WrongFragment(SerialLink):
            def write(self, buf):
                super().write(out_of_order if buf == expected else buf)
                return len(buf)
        links = iter([WrongFragment(b), SerialLink(b)])
        output = io.StringIO()
        with patch.object(sender.time, "sleep"), redirect_stdout(output):
            sender.send("test", IMAGE, False, lambda _: next(links), (TimeoutError,))
        self.assertEqual(output.getvalue().count("Starting with packet 2."), 2)
        self.assertEqual(bytes(b.cpu.mem_read(A + PAYLOAD, len(IMAGE))), IMAGE)

    def test_packet_count_on_reconnect_and_short_last_packet(self):
        image = (ROOT / runner.DEFAULT_IMAGE).read_bytes()
        total = (len(image) + sender.BLOCK - 1) // sender.BLOCK
        board = Board()
        def contact(stop_after=None):
            output = io.StringIO()
            with redirect_stdout(output):
                sender.send("test", image, False, lambda _: SerialLink(board), (TimeoutError,), stop_after)
            return output.getvalue()
        self.assertIn(f"Board has 0/{total} packets saved.", contact(8 * sender.BLOCK))
        # Inspect the eighth checkpoint in flash independently of the firmware API.
        self.assertEqual(bytes(board.cpu.mem_read(A + 64 + 7 * 8 + 4, 4)), struct.pack("<I", 8))
        board = board.reset()
        output = contact()
        self.assertIn(f"Board has 8/{total} packets saved.", output)
        self.assertIn("Starting with packet 9.", output)
        self.assertEqual(bytes(board.cpu.mem_read(A + PAYLOAD, len(image))), image)
        board = board.reset()
        output = contact()
        self.assertIn(f"Board has {total}/{total} packets saved.", output)
        self.assertNotIn("Starting with packet", output)

    def test_timed_passes_with_one_powered_board(self):
        image = (ROOT / runner.DEFAULT_IMAGE).read_bytes()
        total = (len(image) + sender.BLOCK - 1) // sender.BLOCK
        board = Board()
        open_seconds, gap = 0.25, 5400.0
        period = open_seconds + gap
        now = 0.0
        online = False
        starts = []
        confirmed = []
        data_indices = []
        output = io.StringIO()
        test = self

        def wait(seconds):
            nonlocal now
            test.assertFalse(online, "port still open between passes")
            test.assertGreater(seconds, 0)
            now += seconds
            test.assertLess(now, (total + 1) * period, "transfer made no progress")

        class TimedLink(SerialLink):
            timeout = 0.1
            write_timeout = 3

            def __enter__(self):
                nonlocal online
                online = True
                starts.append(now)
                confirmed.append(self.board.call("Store_PacketsSaved"))
                return self

            def __exit__(self, *exc):
                nonlocal online
                online = False

            def write(self, buf):
                nonlocal now
                end = starts[-1] + open_seconds
                test.assertLess(now, end)
                now += len(buf) * 10 / sender.BAUD
                test.assertLessEqual(now, end)
                if buf[1] == sender.DATA | sender.PACKET_UNITS:
                    raw = buf[1:-1].replace(b"\x7d\x5e", b"\x7e").replace(b"\x7d\x5d", b"\x7d")
                    data_indices.append(int.from_bytes(raw[5:9], "little"))
                return super().write(buf)

            def read(self, n):
                nonlocal now
                end = starts[-1] + open_seconds
                test.assertLess(now, end)
                # The last data ACK in pass 1 arrives too late to use.
                if len(starts) == 1 and len(data_indices) == 3:
                    now += min(self.timeout, end - now)
                    return b""
                now += 10 / sender.BAUD
                return super().read(n)

        with patch.object(sender.time, "monotonic", lambda: now), patch.object(sender.time, "sleep", wait):
            with redirect_stdout(output):
                sender.send("test", image, True, lambda _: TimedLink(board), (TimeoutError,),
                            contact_window=(open_seconds, gap))
        last, counts = runner.verify_windows(output.getvalue().splitlines(), total)
        self.assertEqual(last, len(starts))
        self.assertEqual([count for _, count in counts], confirmed)
        self.assertGreaterEqual(len(starts), 3)
        self.assertEqual(starts, [i * period for i in range(len(starts))])
        self.assertEqual(confirmed[1], 3)
        self.assertEqual(confirmed, sorted(set(confirmed)))
        self.assertEqual(data_indices, list(range(total)))
        for count in confirmed:
            self.assertIn(f"Board has {count}/{total} packets saved.", output.getvalue())
        self.assertEqual(board.call("Store_PacketsSaved"), total)
        self.assertEqual(bytes(board.cpu.mem_read(A + PAYLOAD, len(image))), image)
        self.assertIn("Complete. The board verified the image CRC-32/MPEG-2.", output.getvalue())

    def test_runner_accepts_different_totals_and_final_ack_loss(self):
        for total in (17, 26, 42):
            with self.subTest(total=total):
                lines = ["Contact window 1 open.", f"Board has 0/{total} packets saved.",
                         "Starting with packet 1.", "Contact window 2 open.",
                         f"Board has 8/{total} packets saved.", "Starting with packet 9.",
                         "Contact window 3 open.", f"Board has {total}/{total} packets saved.",
                         sender.VERIFIED]
                self.assertEqual(runner.verify_windows(lines, total),
                                 (3, [(1, 0), (2, 8), (3, total)]))
                with self.assertRaises(RuntimeError):
                    runner.verify_windows(lines, total + 1)

    def test_runner_rejects_bad_resume_or_unverified_completion(self):
        lines = ["Contact window 1 open.", "Board has 0/26 packets saved.",
                 "Starting with packet 1.", "Contact window 2 open.",
                 "Board has 8/26 packets saved.", "Starting with packet 9.",
                 "Saved 26/26 packets.", sender.VERIFIED]
        self.assertEqual(runner.verify_windows(lines, 26), (2, [(1, 0), (2, 8)]))
        with self.assertRaises(RuntimeError):
            runner.verify_windows(lines[:-1], 26)
        lines[5] = "Starting with packet 10."
        with self.assertRaises(RuntimeError):
            runner.verify_windows(lines, 26)

    def test_crc_protocol_byte_offsets(self):
        b = self.b.reset()
        link = SerialLink(b)
        self.assertEqual(sender.exchange(link, sender.BEGIN, ID, len(IMAGE)), (sender.READY, 512))
        self.assertEqual(sender.exchange(link, sender.DATA, ID, 512, IMAGE[512:1024]), (sender.READY, 1024))
        self.assertEqual(b.reset().call("Store_PacketsSaved"), 2)

    def test_new_sender_with_byte_only_receiver(self):
        class OldReceiver(SerialLink):
            def write(self, buf):
                if buf[1] & sender.PACKET_UNITS:
                    self.board.tx.extend(sender.encode(struct.pack("<BII", 0x84, ID, 0)))
                    return len(buf)
                return super().write(buf)
        output = io.StringIO()
        with redirect_stdout(output):
            sender.send("test", IMAGE, False, lambda _: OldReceiver(self.b), (TimeoutError,))
        self.assertIn("Board has 1/3 packets saved.", output.getvalue())
        self.assertEqual(self.b.reset().begin(), 1)


if __name__ == "__main__":
    unittest.main()
