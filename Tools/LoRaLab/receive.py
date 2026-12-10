"""只接收 R120 课堂测试包。输入为接收端串口字节流或其原始二进制记录。

python receive.py --file rx.bin --receiver A
python receive.py --port COM7 --baud 9600 --receiver B --trace

设备时间是发送端的毫秒计数。缺失只统计已见序号之间的空位，迟到帧可回填。
--trace 记录 PC 读到字节及完整帧的本地时间。USB 缓冲和管道均可能合并或拆分数据。
"""
import argparse
from bisect import bisect_right
from contextlib import closing
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
import struct
import subprocess
import sys
from time import monotonic_ns


TARGET = {1: "A", 2: "B", 255: "广播"}
LENGTHS = (32, 64, 96, 128)


def tunnel_crc(data):
    """MAVLink X.25，依次覆盖去掉 STX 的头、载荷及 TUNNEL CRC_EXTRA。"""
    crc = 0xFFFF
    for byte in data + b"\x93":
        tmp = byte ^ (crc & 0xFF)
        tmp ^= (tmp << 4) & 0xFF
        crc = (crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)
    return crc


@dataclass(frozen=True)
class Packet:
    device: int
    target: int
    round_id: int
    sequence: int
    sent_ms: int
    length: int


class Parser:
    """保留未完成的帧。输入分块不代表串口帧或无线分包边界。"""

    def __init__(self):
        self.buffer = bytearray()
        self.bad_crc = self.bad_format = self.truncated = 0

    def feed(self, chunk, final=False):
        buf = self.buffer
        buf.extend(chunk)
        while buf:
            start = buf.find(b"\xfd")
            if start < 0:
                buf.clear()
                return
            del buf[:start]
            if len(buf) < 12:
                if final:
                    self.truncated += 1
                    buf.clear()
                return
            size = buf[1] + 12
            # 仅识别无签名 MAVLink2 TUNNEL (385)，专用类型 0x8050。
            if (size not in LENGTHS or buf[2:4] != b"\0\0" or
                    buf[6:12] != b"\xbf\x81\x01\x00\x50\x80"):
                del buf[0]
                continue
            if len(buf) < size:
                # 截断后若已拼入下一帧，先验证后续帧头，避免把轮号中的 FD 误当边界。
                next_start = buf.find(b"\xfd", 1)
                while next_start >= 0 and next_start + 32 <= len(buf):
                    end = next_start + buf[next_start + 1] + 12
                    if (end <= len(buf) and end - next_start in LENGTHS and
                            buf[next_start + 6:next_start + 12] == b"\xbf\x81\x01\x00\x50\x80" and
                            tunnel_crc(buf[next_start + 1:end - 2]) == int.from_bytes(buf[end - 2:end], "little")):
                        break
                    next_start = buf.find(b"\xfd", next_start + 1)
                else:
                    next_start = -1
                if not final and next_start < 0:
                    return
                self.truncated += 1
                del buf[0]
                continue
            frame = bytes(buf[:size])
            if tunnel_crc(frame[1:-2]) != int.from_bytes(frame[-2:], "little"):
                self.bad_crc += 1
                del buf[0]
                continue
            del buf[:size]
            packet = Packet(*struct.unpack_from("<BBIIIB", frame, 15))
            if (frame[12:14] != b"\0\0" or frame[14] != size - 17 or
                    not 1 <= packet.device <= 250 or packet.device != frame[5] or
                    packet.target not in TARGET or packet.length != size or
                    frame[30:-2] != b"\xa5" * (size - 32)):
                self.bad_format += 1
                continue
            yield packet


@dataclass
class Stats:
    """按连续区间保存已收序号，正常连续发送只需一个区间，支持 uint32 回绕。"""
    unique: int = 0
    duplicates: int = 0
    reordered: int = 0
    ranges: list = field(default_factory=list)
    length_counts: dict = field(default_factory=dict)

    @property
    def missing(self):
        if not self.ranges:
            return 0
        return self.ranges[-1][1] - self.ranges[0][0] + 1 - self.unique

    def add(self, seq, frame_length):
        ranges = self.ranges
        if ranges:
            high = ranges[-1][1]
            seq = high + ((seq - high + 2**31) % 2**32 - 2**31)
        pos = bisect_right(ranges, (seq, float("inf")))
        if pos and ranges[pos - 1][1] >= seq:
            self.duplicates += 1
            return "重复"
        late = bool(ranges and seq < ranges[-1][1])
        self.reordered += int(late)
        self.unique += 1
        self.length_counts[frame_length] = self.length_counts.get(frame_length, 0) + 1
        left = pos - 1 if pos and ranges[pos - 1][1] == seq - 1 else pos
        right = pos + 1 if pos < len(ranges) and ranges[pos][0] == seq + 1 else pos
        lo = ranges[left][0] if left < pos else seq
        hi = ranges[pos][1] if right > pos else seq
        ranges[left:right] = [(lo, hi)]
        return "乱序" if late else "收到"


class Monitor:
    """按设备、轮号、目标隔离统计，不给接收端以外的目标记成功。"""

    def __init__(self, receiver=None):
        self.receiver = receiver
        self.groups = {}
        self.foreign = 0

    def observe(self, packet):
        target = TARGET[packet.target]
        label = (f"设备={packet.device} 轮={packet.round_id} 目标={target} "
                 f"序号={packet.sequence} 帧长={packet.length}B 发送时间={packet.sent_ms}ms")
        if self.receiver and packet.target != 255 and target != self.receiver:
            self.foreign += 1
            return f"非本机目标，未计入  {label}"
        key = (packet.device, packet.round_id, target)
        stats = self.groups.setdefault(key, Stats())
        result = stats.add(packet.sequence, packet.length)
        return f"{result}  {label}  {summary(stats)}"


def summary(stats, include_lengths=False):
    detail = ""
    if include_lengths:
        sizes = sorted(stats.length_counts.items())
        total = sum(length * count for length, count in sizes)
        detail = " 帧长分布=" + "、".join(f"{length}B×{count}" for length, count in sizes)
        detail += f" 去重帧字节={total}B"
    return (f"实收去重={stats.unique} 重复={stats.duplicates} "
            f"序号间缺失={stats.missing} 乱序={stats.reordered}{detail}")


def receiver_exe():
    """只查找随脚本交付的程序和本工程的构建产物，拒绝重定向到别处的链接。"""
    folder = Path(__file__).resolve().parent
    paths = [folder / "ReceiverStream.exe"]
    if folder.name == "LoRaLab" and folder.parent.name == "Tools":
        project = folder.parent.parent
        if (project / "Framework" / "Src" / "px4lite_lora_test.c").is_file():
            paths.append(project / "build" / "LoRaLab" / "ReceiverStream.exe")
    for path in paths:
        if path.is_file() and path.resolve() == path:
            return path
    raise OSError("未找到配套 ReceiverStream.exe，请将它放在脚本旁或安装 pyserial")


def windows_chunks(args):
    """读取本机只收助手的二进制标准输出，诊断保留在标准错误流。"""
    cmd = [str(receiver_exe()), args.port, str(args.baud)]
    child = subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE)
    try:
        while True:
            data = child.stdout.read1(4096)
            if not data:
                break
            yield data
        code = child.wait()
        if code:
            raise OSError(f"ReceiverStream.exe 异常退出，退出码 {code}")
    finally:
        child.stdout.close()
        if child.poll() is None:
            child.terminate()
            try:
                child.wait(timeout=2)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()


def chunks(args):
    """串口只调用 read，关闭流控，不向模块发送配置、应答或测试数据。"""
    if args.file:
        with open(args.file, "rb") as stream:
            yield from iter(lambda: stream.read(4096), b"")
        return
    try:
        import serial
    except ImportError as exc:
        if sys.platform == "win32":
            yield from windows_chunks(args)
            return
        raise OSError("串口模式需要 pyserial，可用 python -m pip install pyserial 安装") from exc
    with closing(serial.Serial(port=None, baudrate=args.baud, timeout=0.2)) as stream:
        stream.dtr = stream.rts = False
        stream.port = args.port
        stream.open()
        while True:
            # 无缓冲时等首字节，有缓冲时只读已经到达的部分，短帧无需等满固定块。
            data = stream.read(min(stream.in_waiting, 4096) or 1)
            if data:
                yield data


def main(argv=None):
    cli = argparse.ArgumentParser(description="R120 LoRa 测试包只读观察器。Ctrl+C 结束串口观察。")
    source = cli.add_mutually_exclusive_group(required=True)
    source.add_argument("--file", help="接收端原始二进制文件")
    source.add_argument("--port", help="串口名，例如 COM7")
    cli.add_argument("--baud", type=int, default=9600, help="串口波特率，默认 9600")
    cli.add_argument("--receiver", choices=("A", "B"), help="只统计本机目标及广播，其他目标单独标记")
    cli.add_argument("--trace", action="store_true", help="串口模式下显示每次非空读取及完整帧的本地时间")
    args = cli.parse_args(argv)
    if args.trace and args.file:
        cli.error("--trace 只适用于 --port，二进制文件不含原始读取时间")
    parser, monitor = Parser(), Monitor(args.receiver)
    previous = None
    arrival = ""
    if args.trace:
        print("以下为 PC 端读取时间。USB、驱动和管道均可能拆分或合并数据，无法据此判定空中分包。", flush=True)
    try:
        with closing(chunks(args)) as source_chunks:
            for chunk in source_chunks:
                if args.trace:
                    tick = monotonic_ns()
                    stamp = datetime.now().isoformat(sep=" ", timespec="milliseconds")
                    gap = "首批" if previous is None else f"{(tick - previous) / 1_000_000:.3f}ms"
                    previous = tick
                    print(f"串口读取={stamp} 间隔={gap} 长度={len(chunk)}B", flush=True)
                    arrival = f"完整帧到达={stamp}  "
                for packet in parser.feed(chunk):
                    print(arrival + monitor.observe(packet), flush=True)
    except KeyboardInterrupt:
        pass
    except (OSError, ValueError) as exc:
        print(f"读取失败，{exc}", file=sys.stderr)
        return 1
    for packet in parser.feed(b"", final=True):
        print(arrival + monitor.observe(packet))
    for (device, run, target), stats in sorted(monitor.groups.items()):
        print(f"汇总  设备={device} 轮={run} 目标={target}  {summary(stats, include_lengths=True)}")
    print(f"有效分组={len(monitor.groups)} 非本机目标={monitor.foreign} "
          f"CRC错误={parser.bad_crc} 格式错误={parser.bad_format} 不完整={parser.truncated}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
