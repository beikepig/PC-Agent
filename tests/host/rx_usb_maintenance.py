import argparse
import importlib.util
import os
import subprocess
import sys
import time
from pathlib import Path

import serial
from serial.tools import list_ports

# APP 的 TinyUSB 复合设备；ROM 下载模式下的 USB-Serial/JTAG 与 USB-OTG 口。
APP_IDS = ("303A:4A01",)
ROM_IDS = ("303A:1001", "303A:0009")
APP_FLASH_OFFSET = "0x20000"
# 退出 ROM 下载模式要用：强制下载标志在 RTC 域，软复位不会清，必须显式写 0。
RTC_CNTL_OPTION1_REG = "0x6000812C"
RTC_CNTL_FORCE_DOWNLOAD_BOOT_MASK = "0x1"
FIRMWARE_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_BIN = FIRMWARE_ROOT / "rx" / "build" / "agent_rx.bin"


def default_python():
    """优先当前解释器；缺少 esptool 时自动查找 ESP-IDF Python。"""
    if importlib.util.find_spec("esptool") is not None:
        return sys.executable
    tools_root = Path(os.environ.get(
        "IDF_TOOLS_PATH", str(Path.home() / ".local" / "share" / "esp-idf-tools")
    ))
    candidates = []
    for pattern in ("python_env/*/Scripts/python.exe", "python_env/*/bin/python"):
        candidates.extend(path for path in tools_root.glob(pattern) if path.is_file())
    if not candidates:
        return sys.executable
    return str(max(candidates, key=lambda path: path.stat().st_mtime))


def normalize_serial(value):
    return "".join(character for character in (value or "") if character.isalnum()).upper()


def port_matches_ids(port, ids):
    text = " ".join(str(value or "") for value in (
        port.hwid, port.description, port.interface, port.manufacturer
    )).upper()
    for vid_pid in ids:
        vid, pid = vid_pid.split(":")
        if vid_pid in text or f"VID_{vid}&PID_{pid}" in text:
            return True
    return False


def wait_for_port(ids, rx_serial=None, timeout=45.0, settle=2.0):
    """等待指定 VID:PID 的串口稳定出现；rx_serial 用于多块板子同时在线时消歧。"""
    deadline = time.monotonic() + timeout
    candidate = None
    candidate_since = None
    while time.monotonic() < deadline:
        matches = [port for port in list_ports.comports() if port_matches_ids(port, ids)]
        if rx_serial:
            # 已知 RX 序列号时只认它：TX 板同样是 303A:1001，
            # 而 RX 复位期间端口会短暂消失，此时绝不能退化成别的板子。
            matches = [port for port in matches
                       if normalize_serial(port.serial_number) == rx_serial]
        if len(matches) == 1:
            if candidate != matches[0].device:
                candidate = matches[0].device
                candidate_since = time.monotonic()
            elif time.monotonic() - candidate_since >= settle:
                return candidate
        elif len(matches) > 1:
            devices = ", ".join(sorted(port.device for port in matches))
            raise RuntimeError(f"检测到多个匹配串口: {devices}，请用 --port 明确指定")
        else:
            candidate = None
            candidate_since = None
        time.sleep(0.25)
    raise TimeoutError(f"等待串口 {'/'.join(ids)} 超时")


def open_port(port_name, timeout=15.0):
    """打开串口，容忍 Windows 已枚举出端口但驱动仍拒绝 open() 的短暂窗口。"""
    deadline = time.monotonic() + timeout
    while True:
        try:
            return serial.Serial(port_name, 115200, timeout=0.1, write_timeout=2.0)
        except serial.SerialException as error:
            if time.monotonic() >= deadline:
                raise
            print(f"RETRY OPEN {port_name}: {error}", flush=True)
            time.sleep(0.2)


def request(port_name, command, expected):
    # write_timeout 必须给：端口枚举正常但 CDC 端点不工作时，写操作会永久阻塞，
    # 没有超时就会整个卡死。
    port = open_port(port_name)
    port.dtr = False
    port.rts = False
    try:
        port.reset_input_buffer()
        port.write(command.encode("ascii") + b"\n")
        port.flush()
        response = bytearray()
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            data = port.read(512)
            if not data:
                continue
            response.extend(data)
            print(data.decode("utf-8", errors="replace"), end="", flush=True)
            if expected.encode("ascii") in response:
                print("PASS")
                return
            if b"ERR " in response:
                raise RuntimeError(response.decode("utf-8", errors="replace"))
        raise TimeoutError(f"等待 {expected} 超时")
    finally:
        port.close()


def flash_rom_port(rom_port, firmware, python_exe):
    """退出 ROM 下载模式必须分两步，绝不能用 esptool 默认的 hard_reset。

    ROM 的 303A:0009 是 USB-OTG 上的 CDC ACM，主机侧 RTS/EN 复位在这块板子上
    不可靠；实测 hard_reset 之后 USB 会留下残留状态，导致下一轮 ROM 枚举失败
    （设备回到 4A01 且 CDC 端点半死、写超时）。同型号板子上连续 3 轮成功的做法：
      1. write_flash 用 --after no_reset，烧完不复位；
      2. 再用 write_mem 把 RTC_CNTL_FORCE_DOWNLOAD_BOOT 写 0，并以
         --after watchdog_reset 触发 RTC 看门狗复位，让芯片干净地重启进 APP。
    """
    common = [
        python_exe, "-m", "esptool", "--chip", "esp32s3",
        "--port", rom_port, "--baud", "460800", "--before", "no_reset",
    ]
    steps = (
        common + ["--after", "no_reset", "write_flash", APP_FLASH_OFFSET, str(firmware)],
        common + ["--after", "watchdog_reset", "write_mem",
                  RTC_CNTL_OPTION1_REG, "0", RTC_CNTL_FORCE_DOWNLOAD_BOOT_MASK],
    )
    for command in steps:
        print("RUN", " ".join(command))
        if subprocess.run(command).returncode != 0:
            raise RuntimeError("esptool 执行失败: " + " ".join(command))


def upgrade(cdc_port, firmware, python_exe):
    port_info = next((item for item in list_ports.comports() if item.device == cdc_port), None)
    rx_serial = normalize_serial(port_info.serial_number if port_info else None)
    if not rx_serial:
        raise RuntimeError("无法确定 RX USB 序列号")

    # 1. CDC DOWNLOAD：固件置 RTC 强制下载位后软复位，ROM 直接进入下载模式。
    request(cdc_port, "DOWNLOAD", "OK DOWNLOAD")

    # 2. 等 ROM 下载口（默认 USB-Serial/JTAG 303A:1001）。
    rom_port = wait_for_port(ROM_IDS, rx_serial)
    print(f"ROM PORT {rom_port}")

    # 3. no_reset 写 flash，再清强制下载位并以 watchdog_reset 重启进 APP。
    flash_rom_port(rom_port, firmware, python_exe)

    # 4. APP 的 CDC 口应重新出现，并用 PING 验证固件真的跑起来了。
    app_port = wait_for_port(APP_IDS, rx_serial)
    print(f"APP PORT {app_port}")
    request(app_port, "PING", "OK PONG")
    print("UPGRADE PASS")


def main():
    parser = argparse.ArgumentParser(description="ESP32 Agent RX CDC 维护工具")
    parser.add_argument("--port", help="APP CDC 串口；不指定时自动查找")
    parser.add_argument("--bin", type=Path, default=DEFAULT_BIN,
                        help=f"升级用的 APP 固件（默认 {DEFAULT_BIN}）")
    parser.add_argument("--python", default=default_python(),
                        help="运行 esptool 的 Python 解释器（默认当前解释器；"
                             "缺少 esptool 时自动查找 ESP-IDF Python）")
    action = parser.add_mutually_exclusive_group()
    action.add_argument("--download", action="store_true",
                        help="CDC DOWNLOAD → ROM 下载模式 → 自动烧录 → PING 验证")
    action.add_argument("--stats", action="store_true")
    action.add_argument("--ping", action="store_true")
    args = parser.parse_args()

    # settle=0：--ping/--stats 只做一次快速查找，不等待设备上线。
    port = args.port or wait_for_port(APP_IDS, timeout=3.0, settle=0.0)
    if args.download:
        if not args.bin.is_file():
            raise FileNotFoundError(f"固件不存在: {args.bin}")
        upgrade(port, args.bin, args.python)
    elif args.stats:
        request(port, "STATS", "OK STATS")
    else:
        request(port, "PING", "OK PONG")


if __name__ == "__main__":
    main()
