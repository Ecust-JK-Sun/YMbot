#!/usr/bin/env python3
"""通过已经启动的 IgH 主站轮询 KL6E-C50 SDO，并将数据保存为 CSV。

示例（在工作区根目录运行）：
sudo python3 src/kl6e_force_sensor/kl6e_force_sensor/kl6e_force_logger.py \
    --interval 0.1 --duration 60 --output logs/force.csv

仅使用 Python 标准库，不依赖 ROS 2。不会启动主站、切换从站状态或置零。
"""

import argparse
import csv
from datetime import datetime
import math
from pathlib import Path
import shutil
import subprocess
import sys
import time


CHANNELS = ("Fx_N", "Fy_N", "Fz_N", "Mx_Nm", "My_Nm", "Mz_Nm")
FIELDS = (
    "timestamp", "elapsed_s", "read_duration_s", "systemTime",
    *CHANNELS, "status", "error",
)


def positive_float(value):
    number = float(value)
    if not math.isfinite(number) or number <= 0:
        raise argparse.ArgumentTypeError("必须为大于 0 的有限数值")
    return number


def nonnegative_float(value):
    number = float(value)
    if not math.isfinite(number) or number < 0:
        raise argparse.ArgumentTypeError("必须为大于等于 0 的有限数值")
    return number


def nonnegative_int(value):
    number = int(value)
    if number < 0:
        raise argparse.ArgumentTypeError("必须为非负整数")
    return number


def read_sdo(args, subindex, data_type):
    command = [
        args.ethercat, "upload", "-m", str(args.master),
        "-p", str(args.position), "-t", data_type,
        "0x6000", str(subindex),
    ]
    try:
        result = subprocess.run(
            command, capture_output=True, text=True, check=True,
            timeout=args.timeout,
        )
    except subprocess.TimeoutExpired as exc:
        raise RuntimeError(
            f"0x6000:{subindex:02X} 读取超时（{args.timeout:g}s）"
        ) from exc
    except subprocess.CalledProcessError as exc:
        detail = (exc.stderr or exc.stdout or "无错误输出").strip()
        raise RuntimeError(f"0x6000:{subindex:02X}: {detail}") from exc

    # IgH 整数输出可能同时包含十六进制和十进制，取最后的十进制值。
    tokens = result.stdout.split()
    try:
        value = int(tokens[-1], 10) if data_type == "int32" else float(tokens[-1])
        if not math.isfinite(value):
            raise ValueError("非有限数值")
        return value
    except (IndexError, ValueError) as exc:
        raise RuntimeError(
            f"0x6000:{subindex:02X} 无法解析输出: {result.stdout.strip()!r}"
        ) from exc


def record(args, output):
    total = 0
    errors = 0
    overruns = 0
    # 使用 x 防止覆盖已有测量记录，每行刷新以保留已完成的采样。
    with output.open("x", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=FIELDS)
        writer.writeheader()
        stream.flush()
        start = time.monotonic()
        next_sample = start
        print(f"记录文件：{output.resolve()}", flush=True)
        print(f"目标间隔：{args.interval:g}s；按 Ctrl+C 停止。", flush=True)
        try:
            while True:
                now = time.monotonic()
                if args.duration and now - start >= args.duration:
                    break
                if now < next_sample:
                    delay = next_sample - now
                    if args.duration:
                        delay = min(delay, max(0, start + args.duration - now))
                    time.sleep(delay)
                    continue

                sample_start = time.monotonic()
                row = {
                    "timestamp": datetime.now().astimezone().isoformat(timespec="milliseconds"),
                    "elapsed_s": f"{sample_start - start:.6f}",
                    "status": "ok", "error": "",
                }
                try:
                    row["systemTime"] = read_sdo(args, 2, "int32")
                    for subindex, channel in enumerate(CHANNELS, start=3):
                        row[channel] = read_sdo(args, subindex, "float")
                except RuntimeError as exc:
                    # 出错后放弃本组剩余读取；缺失值留空，不伪造为 0。
                    row["status"] = "error"
                    row["error"] = str(exc)
                    errors += 1
                    print(f"读取失败：{exc}", file=sys.stderr, flush=True)

                sample_end = time.monotonic()
                row["read_duration_s"] = f"{sample_end - sample_start:.6f}"
                writer.writerow(row)
                stream.flush()
                total += 1
                next_sample += args.interval
                if next_sample < sample_end:
                    overruns += 1
                    if overruns == 1:
                        print("读取耗时超过目标间隔，将跳过错过的周期。", file=sys.stderr)
                    # 保持原时间网格，不对过期采样进行突发补读。
                    skipped = math.floor((sample_end - next_sample) / args.interval) + 1
                    next_sample += skipped * args.interval
        except KeyboardInterrupt:
            print("\n已停止采集。", flush=True)
        finally:
            print(f"已保存 {total} 组，错误 {errors} 组，超期 {overruns} 次。", flush=True)
    return 1 if errors else 0


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--interval", type=positive_float, default=0.1, help="目标采样间隔，单位秒（默认 0.1）")
    parser.add_argument("--duration", type=nonnegative_float, default=0, help="记录时长，单位秒；0 表示持续记录（默认）")
    parser.add_argument("--output", type=Path, help="CSV 路径；已有文件不会被覆盖")
    parser.add_argument("--master", type=nonnegative_int, default=0, help="主站编号（默认 0）")
    parser.add_argument("--position", type=nonnegative_int, default=0, help="从站位置（默认 0）")
    parser.add_argument("--timeout", type=positive_float, default=2.0, help="每次 SDO 命令超时秒数（默认 2）")
    parser.add_argument("--ethercat", default="ethercat", help="ethercat 可执行文件路径")
    args = parser.parse_args()
    executable = shutil.which(args.ethercat)
    if executable is None:
        parser.error("找不到 ethercat，请用 --ethercat 指定完整路径")
    args.ethercat = executable
    output = args.output or Path("logs") / datetime.now().strftime("kl6e_force_%Y%m%d_%H%M%S_%f.csv")
    try:
        output.parent.mkdir(parents=True, exist_ok=True)
        return record(args, output)
    except OSError as exc:
        print(f"采集失败：{exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
