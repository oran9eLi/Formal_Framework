"""R120 只读观察器测试。运行 python -B test_receive.py。"""
from contextlib import redirect_stderr, redirect_stdout
from dataclasses import replace
from io import StringIO
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock, patch

import receive
from receive import Monitor, Parser, Stats, main, tunnel_crc


# 由 test_lora_test_packet.c 引入的真实发送器生成，去掉模块消费的三字节前缀。
# 保留 C 端 CRC 常量，避免用待测 Python 实现自证正确。
FRAMES = [
    bytes.fromhex("fd140000002abf810100508000000f2a013412cdab0100000088130000203b4f"),
    bytes.fromhex("fd340000012abf810100508000002f2a023412cdab020000008913000040" + "a5"*32 + "535c"),
    bytes.fromhex("fd540000022abf810100508000004f2aff3412cdab030000008a13000060" + "a5"*64 + "06ea"),
    bytes.fromhex("fd740000032abf810100508000006f2a013412cdab040000008b13000080" + "a5"*96 + "7133"),
]


class ReceiveTest(unittest.TestCase):
    def test_real_frames_fragmented_and_joined(self):
        wire = b"noise" + b"".join(FRAMES)
        for chunk_size in (1, 3, 13, 64, len(wire)):
            parser = Parser()
            packets = []
            for i in range(0, len(wire), chunk_size):
                packets.extend(parser.feed(wire[i:i + chunk_size]))
            self.assertEqual([p.length for p in packets], [32, 64, 96, 128])
            self.assertEqual([p.target for p in packets], [1, 2, 255, 1])
            self.assertEqual([p.sequence for p in packets], [1, 2, 3, 4])
            self.assertEqual([p.sent_ms for p in packets], list(range(5000, 5004)))
            self.assertTrue(all(p.device == 42 and p.round_id == 0xABCD1234 for p in packets))
            self.assertFalse(parser.bad_crc or parser.bad_format or parser.buffer)

    def test_bad_crc_type_length_destination_and_resync(self):
        parser = Parser()
        damaged = bytearray(FRAMES[0])
        damaged[-1] ^= 1
        self.assertEqual(list(parser.feed(damaged)), [])
        self.assertEqual(parser.bad_crc, 1)
        for offset in (7, 10, 12, 14, 15, 16, 29, 30):
            damaged = bytearray(FRAMES[1])
            damaged[offset] ^= 0x80
            damaged[-2:] = tunnel_crc(damaged[1:-2]).to_bytes(2, "little")
            self.assertEqual(list(parser.feed(damaged)), [])
        self.assertEqual(parser.bad_format, 6)
        self.assertEqual(list(parser.feed(FRAMES[3][:18])), [])
        self.assertEqual([p.length for p in parser.feed(FRAMES[0])], [32])
        self.assertEqual(parser.truncated, 1)
        self.assertEqual(list(parser.feed(FRAMES[1][:19], final=True)), [])
        self.assertEqual(parser.truncated, 2)

    def test_sequence_holes_late_duplicate_and_wrap(self):
        stats = Stats()
        for seq in (100, 103, 101, 101):
            stats.add(seq, 32)
        self.assertEqual((stats.unique, stats.missing, stats.reordered, stats.duplicates), (3, 1, 1, 1))
        stats.add(102, 32)
        self.assertEqual((stats.missing, stats.reordered, stats.ranges), (0, 2, [(100, 103)]))
        stats = Stats()
        for seq in (0xFFFFFFFE, 1, 0, 0xFFFFFFFF, 0):
            stats.add(seq, 32)
        self.assertEqual((stats.unique, stats.missing, stats.reordered, stats.duplicates), (4, 0, 2, 1))

    def test_grouping_and_receiver_filter(self):
        a, b, broadcast, _ = Parser().feed(b"".join(FRAMES))
        for receiver, local, other in (("A", a, b), ("B", b, a)):
            monitor = Monitor(receiver)
            self.assertIn("非本机目标", monitor.observe(other))
            self.assertEqual(monitor.foreign, 1)
            for packet in (local, broadcast, replace(local, device=7), replace(local, round_id=4)):
                monitor.observe(packet)
            self.assertEqual(len(monitor.groups), 4)
            self.assertTrue(all(s.unique == 1 and not s.missing for s in monitor.groups.values()))

    def test_binary_file(self):
        output = StringIO()
        with TemporaryDirectory() as folder, redirect_stdout(output):
            path = Path(folder) / "rx.bin"
            path.write_bytes(b"".join(FRAMES))
            self.assertEqual(main(["--file", str(path), "--receiver", "A"]), 0)
        self.assertIn("有效分组=2 非本机目标=1", output.getvalue())
        self.assertIn("实收去重=2 重复=0 序号间缺失=2", output.getvalue())

    def test_length_summary_uses_crc_valid_unique_local_frames(self):
        bad = bytearray(FRAMES[0])
        bad[-1] ^= 1
        output = StringIO()
        with TemporaryDirectory() as folder, redirect_stdout(output):
            path = Path(folder) / "rx.bin"
            path.write_bytes(FRAMES[0] + FRAMES[0] + bad + b"".join(FRAMES[1:]))
            self.assertEqual(main(["--file", str(path), "--receiver", "A"]), 0)
        lines = output.getvalue().splitlines()
        unicast = next(line for line in lines if line.startswith("汇总") and "目标=A " in line)
        self.assertIn("实收去重=2 重复=1", unicast)
        self.assertIn("帧长分布=32B×1、128B×1 去重帧字节=160B", unicast)
        self.assertIn("帧长分布=96B×1 去重帧字节=96B", output.getvalue())
        self.assertIn("非本机目标=1 CRC错误=1", lines[-1])

    def test_trace_rejects_files(self):
        with redirect_stderr(StringIO()), self.assertRaises(SystemExit) as stopped:
            main(["--file", "rx.bin", "--trace"])
        self.assertEqual(stopped.exception.code, 2)

    def test_serial_read_only(self):
        class Serial:
            closed = False
            sizes = []

            def __init__(self, port, baudrate, timeout):
                self.parts = [b"", FRAMES[1][:1], FRAMES[1][1:]]

            def open(self):
                assert not self.dtr and not self.rts and self.port == "COM7"

            @property
            def in_waiting(self):
                return len(self.parts[0]) if self.parts else 0

            def read(self, size):
                if not self.parts:
                    raise KeyboardInterrupt
                Serial.sizes.append(size)
                return self.parts.pop(0)

            def close(self):
                Serial.closed = True

        output = StringIO()
        with patch.dict(sys.modules, {"serial": type("Stub", (), {"Serial": Serial})}), redirect_stdout(output):
            with patch("receive.monotonic_ns", side_effect=[1_000_000, 3_500_000]):
                self.assertEqual(main(["--port", "COM7", "--receiver", "B", "--trace"]), 0)
        self.assertTrue(Serial.closed)
        self.assertEqual(Serial.sizes, [1, 1, 63])
        self.assertEqual(output.getvalue().count("串口读取="), 2)
        self.assertIn("间隔=首批 长度=1B", output.getvalue())
        self.assertIn("间隔=2.500ms 长度=63B", output.getvalue())
        self.assertEqual(output.getvalue().count("完整帧到达="), 1)
        self.assertIn("目标=B 序号=2 帧长=64B", output.getvalue())

    def test_windows_trusted_executable_locations(self):
        with TemporaryDirectory() as temp:
            root = Path(temp).resolve()
            folder = root / "Tools" / "LoRaLab"
            folder.mkdir(parents=True)
            output = root / "build" / "LoRaLab" / "ReceiverStream.exe"
            output.parent.mkdir(parents=True)
            output.touch()
            with patch.object(receive, "__file__", str(folder / "receive.py")):
                with self.assertRaises(OSError):
                    receive.receiver_exe()
                source = root / "Framework" / "Src" / "px4lite_lora_test.c"
                source.parent.mkdir(parents=True)
                source.touch()
                self.assertEqual(receive.receiver_exe(), output)
                local = folder / "ReceiverStream.exe"
                local.touch()
                self.assertEqual(receive.receiver_exe(), local)

    def run_native(self, data, exit_code=0):
        child = Mock()
        child.stdout.read1.side_effect = data
        child.wait.return_value = exit_code
        child.poll.return_value = exit_code
        output, errors = StringIO(), StringIO()
        with patch.dict(sys.modules, {"serial": None}), patch.object(sys, "platform", "win32"):
            with patch("receive.receiver_exe", return_value="X:/Lab/ReceiverStream.exe"), \
                    patch("receive.subprocess.Popen", return_value=child) as spawn, \
                    redirect_stdout(output), redirect_stderr(errors):
                result = main(["--port", "COM7", "--baud", "9600", "--trace"])
                spawn.assert_called_once_with(["X:/Lab/ReceiverStream.exe", "COM7", "9600"],
                                              stdin=receive.subprocess.DEVNULL, stdout=receive.subprocess.PIPE)
        child.stdout.close.assert_called_once()
        return result, child, output.getvalue(), errors.getvalue()

    def test_native_fragmented_pipe_and_clean_exit(self):
        status, child, output, errors = self.run_native([FRAMES[0][:4], FRAMES[0][4:] + FRAMES[1], b""])
        self.assertEqual((status, errors), (0, ""))
        self.assertEqual(child.stdout.read1.call_count, 3)
        self.assertEqual(output.count("串口读取="), 2)
        self.assertEqual(output.count("完整帧到达="), 2)
        child.terminate.assert_not_called()

    def test_native_interrupted_and_error_exit(self):
        status, child, _, _ = self.run_native([KeyboardInterrupt], None)
        self.assertEqual(status, 0)
        child.terminate.assert_called_once()
        child.wait.assert_called_once_with(timeout=2)
        status, _, _, errors = self.run_native([b""], 7)
        self.assertEqual(status, 1)
        self.assertIn("退出码 7", errors)


if __name__ == "__main__":
    unittest.main()
