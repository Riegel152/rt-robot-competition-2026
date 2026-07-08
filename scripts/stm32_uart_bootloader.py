#!/usr/bin/env python3
"""Minimal STM32 ROM UART bootloader helper.

This script is intentionally small and conservative. It is meant for safe
bring-up when stm32flash/STM32CubeProgrammer is not installed on the RK3588.
It supports identify and writing a binary at 0x08000000 through the STM32 ROM
bootloader protocol.
"""

from __future__ import annotations

import argparse
import pathlib
import sys
import time

try:
    import serial
except ImportError as exc:  # pragma: no cover - host environment guard
    raise SystemExit("pyserial is required: python3 -m pip install pyserial") from exc


ACK = 0x79
NACK = 0x1F
FLASH_BASE = 0x08000000


class BootloaderError(RuntimeError):
    pass


def xor_checksum(data: bytes) -> int:
    value = 0
    for byte in data:
        value ^= byte
    return value & 0xFF


def read_exact(port: serial.Serial, count: int, label: str) -> bytes:
    data = port.read(count)
    if len(data) != count:
        raise BootloaderError(f"timeout while reading {label}: got {data.hex() or '<none>'}")
    return data


def read_ack(port: serial.Serial, label: str) -> None:
    data = read_exact(port, 1, label)
    value = data[0]
    if value == ACK:
        return
    if value == NACK:
        raise BootloaderError(f"NACK while waiting for {label}")
    raise BootloaderError(f"unexpected byte while waiting for {label}: 0x{value:02x}")


def send_command(port: serial.Serial, command: int) -> None:
    port.write(bytes([command, command ^ 0xFF]))
    port.flush()
    read_ack(port, f"command 0x{command:02x}")


def connect(port: serial.Serial, attempts: int) -> None:
    for attempt in range(1, attempts + 1):
        port.reset_input_buffer()
        port.reset_output_buffer()
        port.write(b"\x7f")
        port.flush()
        data = port.read(1)
        if data and data[0] == ACK:
            print(f"BOOTLOADER_ACK attempt={attempt}")
            return
        shown = data.hex() if data else "none"
        print(f"BOOTLOADER_SYNC attempt={attempt} response={shown}")
        time.sleep(0.25)
    raise BootloaderError("no bootloader ACK; set BOOT0=1, reset STM32, then retry")


def get_commands(port: serial.Serial) -> list[int]:
    send_command(port, 0x00)
    length = read_exact(port, 1, "GET length")[0]
    payload = read_exact(port, length + 1, "GET payload")
    read_ack(port, "GET final ACK")
    version = payload[0]
    commands = list(payload[1:])
    print(f"BOOTLOADER_VERSION=0x{version:02x}")
    print("BOOTLOADER_COMMANDS=" + ",".join(f"0x{x:02x}" for x in commands))
    return commands


def get_id(port: serial.Serial) -> int:
    send_command(port, 0x02)
    length = read_exact(port, 1, "GET_ID length")[0]
    payload = read_exact(port, length + 1, "GET_ID payload")
    read_ack(port, "GET_ID final ACK")
    if len(payload) < 2:
        raise BootloaderError(f"short chip id payload: {payload.hex()}")
    chip_id = int.from_bytes(payload[-2:], "big")
    print(f"STM32_CHIP_ID=0x{chip_id:04x}")
    return chip_id


def extended_mass_erase(port: serial.Serial) -> None:
    send_command(port, 0x44)
    payload = b"\xff\xff"
    port.write(payload + bytes([xor_checksum(payload)]))
    port.flush()
    read_ack(port, "extended mass erase")
    print("ERASE_OK")


def write_memory(port: serial.Serial, address: int, data: bytes) -> None:
    if address % 4 != 0:
        raise BootloaderError("write address must be 4-byte aligned")
    if not data:
        return
    if len(data) > 256:
        raise BootloaderError("write chunk must be <=256 bytes")
    if len(data) % 4 != 0:
        data += b"\xff" * (4 - (len(data) % 4))

    send_command(port, 0x31)
    address_bytes = address.to_bytes(4, "big")
    port.write(address_bytes + bytes([xor_checksum(address_bytes)]))
    port.flush()
    read_ack(port, f"write address 0x{address:08x}")

    payload = bytes([len(data) - 1]) + data
    port.write(payload + bytes([xor_checksum(payload)]))
    port.flush()
    read_ack(port, f"write data 0x{address:08x}")


def go(port: serial.Serial, address: int) -> None:
    send_command(port, 0x21)
    address_bytes = address.to_bytes(4, "big")
    port.write(address_bytes + bytes([xor_checksum(address_bytes)]))
    port.flush()
    read_ack(port, f"go 0x{address:08x}")
    print(f"GO_OK address=0x{address:08x}")


def guard_port_name(port_name: str, allow_unsafe_port: bool) -> None:
    lowered = port_name.lower()
    blocked = ["wheeltec_lidar", "ttyacm0"]
    if not allow_unsafe_port and any(item in lowered for item in blocked):
        raise SystemExit(
            f"Refusing unsafe port {port_name}. Use /dev/ttyCH341USB0 for STM32, "
            "or pass --allow-unsafe-port only after confirming it is not LiDAR."
        )


def open_port(port_name: str, baud: int) -> serial.Serial:
    return serial.Serial(
        port_name,
        baudrate=baud,
        bytesize=serial.EIGHTBITS,
        parity=serial.PARITY_EVEN,
        stopbits=serial.STOPBITS_ONE,
        timeout=0.5,
        write_timeout=1.0,
    )


def main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="/dev/ttyCH341USB0")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--attempts", type=int, default=8)
    parser.add_argument("--allow-unsafe-port", action="store_true")

    subparsers = parser.add_subparsers(dest="command", required=True)
    subparsers.add_parser("identify")

    flash_parser = subparsers.add_parser("flash")
    flash_parser.add_argument("binary", type=pathlib.Path)
    flash_parser.add_argument("--address", type=lambda x: int(x, 0), default=FLASH_BASE)
    flash_parser.add_argument("--go", action="store_true")
    flash_parser.add_argument("--yes-i-know-this-erases-flash", action="store_true")

    go_parser = subparsers.add_parser("go")
    go_parser.add_argument("--address", type=lambda x: int(x, 0), default=FLASH_BASE)

    args = parser.parse_args(argv)
    guard_port_name(args.port, args.allow_unsafe_port)

    with open_port(args.port, args.baud) as port:
        connect(port, args.attempts)

        if args.command == "identify":
            get_commands(port)
            get_id(port)
            return 0

        if args.command == "go":
            go(port, args.address)
            return 0

        if args.command == "flash":
            if not args.yes_i_know_this_erases_flash:
                raise SystemExit("Refusing to erase flash without --yes-i-know-this-erases-flash")
            data = args.binary.read_bytes()
            if not data:
                raise SystemExit(f"empty binary: {args.binary}")
            print(f"FLASH_IMAGE={args.binary} bytes={len(data)} address=0x{args.address:08x}")
            commands = get_commands(port)
            if 0x31 not in commands:
                raise BootloaderError("bootloader does not report WRITE_MEMORY command")
            if 0x44 not in commands:
                raise BootloaderError("bootloader does not report EXTENDED_ERASE command")
            get_id(port)
            extended_mass_erase(port)
            for offset in range(0, len(data), 256):
                chunk = data[offset : offset + 256]
                write_memory(port, args.address + offset, chunk)
                print(f"WRITE_OK address=0x{args.address + offset:08x} bytes={len(chunk)}")
            print("FLASH_OK")
            if args.go:
                go(port, args.address)
            return 0

    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main(sys.argv[1:]))
    except BootloaderError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        raise SystemExit(2) from exc

