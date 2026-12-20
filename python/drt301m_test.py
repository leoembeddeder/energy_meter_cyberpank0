"""Проверка стендового снимка DRT-301M после перезапуска STM32U385."""

import argparse
import re
import struct
import sys
import time
from datetime import datetime, timedelta
from pathlib import Path

from pymodbus.client import ModbusSerialClient
from pymodbus.exceptions import ModbusException


LOG = Path(__file__).resolve().parents[1] / "drt-301m-energy-meter" / "Response.log"


def reference_blocks():
    # В журнале часть CRC заменена на xx. Сравниваем данные, CRC линии проверяет pymodbus.
    blocks = {}
    for line in LOG.read_text(encoding="utf-8").splitlines():
        match = re.match(r"^(0x\w+) Response \[([^]]+)\]", line)
        if not match:
            continue
        address = int(match[1], 16)
        frame = bytes.fromhex(match[2].replace(":", " ").replace("xx", "00"))
        if frame[:2] != b"\x01\x03" or len(frame) != frame[2] + 5 or frame[2] % 2:
            raise ValueError(f"Invalid reference frame at {address:04X}")
        blocks[address] = list(struct.unpack(f">{frame[2] // 2}H", frame[3:-2]))
    if len(blocks) != 87 or 0x004E not in blocks:
        raise ValueError("Expected 87 reference blocks in Response.log")
    blocks[0x004E] = [0, 50]  # В журнале здесь повторяется напряжение L3.
    del blocks[0xF000]  # Аппаратные часы проверяются отдельно от снимка.
    return blocks


def clock_words(stamp):
    if not 2000 <= stamp.year <= 2099:
        raise ValueError("RTC year must be in 2000..2099")
    # Формат DRT: ss mm hh w DD MM YY 20, воскресенье = 0.
    return list(struct.unpack(">4H", bytes.fromhex(stamp.strftime("%S%M%H0%w%d%m%y20"))))


def clock_time(words):
    digits = struct.pack(">4H", *words).hex()
    if not digits.isdecimal() or digits[14:] != "20":
        raise ValueError(f"Invalid RTC BCD: {digits}")
    ss, mm, hh, weekday, day, month, year, _ = map(int, re.findall("..", digits))
    stamp = datetime(2000 + year, month, day, hh, mm, ss)
    if weekday != stamp.isoweekday() % 7:
        raise ValueError(f"Incorrect RTC weekday {weekday} for {stamp.date()}")
    return stamp


def check(client, slave, test_writes, sync_clock=False):
    def validate(response, address, exception):
        actual = response.exception_code if response.isError() else 0
        if actual != exception:
            raise ValueError(f"{address:04X}: expected exception {exception}, got {response}")

    def read(address, count, expected=None, exception=0):
        response = client.read_holding_registers(address, count=count, device_id=slave)
        validate(response, address, exception)
        if exception:
            return
        words = response.registers
        if len(words) != count or (expected is not None and words != expected):
            raise ValueError(f"{address:04X}: expected {expected}, got {words}")
        return words

    def write(address, words, exception=0):
        response = client.write_registers(address, words, device_id=slave)
        validate(response, address, exception)
        if not exception and (response.address != address or response.count != len(words)):
            raise ValueError(f"{address:04X}: incorrect FC16 acknowledgement")

    blocks = reference_blocks()
    for address, words in blocks.items():
        read(address, len(words), words)
    number = read(0xF600, 2)
    print(f"PASS: {len(blocks)} reference blocks, meter number {number[0]:04X}{number[1]:04X}")

    # Чтение с младшего слова, через границу параметров и в конце архива.
    read(0x0011, 4, [224, 0, 230, 0])
    read(0xF112, 3, blocks[0xF111][1:4])
    read(0xF4CA, 1, [0])
    for address, count in [(0x0015, 2), (0xF11A, 2), (0xF4D1, 1), (0xF800, 1)]:
        read(address, count, exception=2)
    print("PASS: partial reads, gaps and write-only register")

    def check_clock(start, elapsed):
        current = clock_time(read(0xF000, 4))
        delta = (current - start).total_seconds()
        if abs(delta - elapsed) > 1 or (elapsed >= 1 and delta < 1):
            raise ValueError(f"RTC: {start} -> {current} in {elapsed:.2f} s")
        return current

    if sync_clock:
        local = datetime.now().replace(microsecond=0)
        write(0xF000, clock_words(local))
        check_clock(local, 0)
    start = clock_time(read(0xF000, 4))
    tick = time.monotonic()
    time.sleep(1.2)
    current = check_clock(start, time.monotonic() - tick)
    print(f"PASS: RTC {start} -> {current}")
    if not test_writes:
        return

    # После теста вернуть исходное время с поправкой на прошедшие секунды.
    original_time = clock_time(read(0xF000, 4))
    tick = time.monotonic()
    try:
        for boundary in (datetime(2024, 2, 28, 23, 59, 59), datetime(2022, 12, 31, 23, 59, 59)):
            write(0xF000, clock_words(boundary))
            started = time.monotonic()
            check_clock(boundary, 0)
            time.sleep(1.2)
            check_clock(boundary, time.monotonic() - started)
        write(0xF000, [0], exception=2)
        write(0xF000, [0, 0x0003, 0x2902, 0x2320], exception=3)
        write(0xF000, [0, 0x0005, 0x2902, 0x2420], exception=3)
        write(0xF000, [0x6A00, 0x2304, 0x2902, 0x2420], exception=3)
        check_clock(boundary, time.monotonic() - started)
    finally:
        restored = original_time + timedelta(seconds=round(time.monotonic() - tick))
        write(0xF000, clock_words(restored))
    check_clock(restored, 0)
    print("PASS: RTC leap day, New Year, Sunday and rejected writes")

    # Только для эмулятора: вернуть исходные блоки даже при ошибке проверки.
    samples = {
        0xF500: [0x3005, 0x1501],
        0xF600: [0x1234, 0xABCD],
        0xF700: [0x0200, 0x0003, 0x3006] * 5,
    }
    for address, sample in samples.items():
        original = read(address, len(sample))
        try:
            write(address, sample)
            read(address, len(sample), sample)
        finally:
            write(address, original)
        read(address, len(original), original)

    write(0x0010, [0, 1], exception=2)
    write(0xF500, [0x1A00, 0], exception=3)
    write(0xF700, samples[0xF700][:-1] + [0x6024], exception=3)
    for address in (0xF500, 0xF700):
        read(address, len(blocks[address]), blocks[address])
    write(0xF800, [5], exception=3)
    write(0xF800, [4])
    read(0xF600, 2, number)
    print("PASS: FC16 settings, readback, validation and restoration")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True, help="COM5 or /dev/ttyACM0")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--slave", type=int, default=1)
    parser.add_argument("--sync-clock", action="store_true", help="Установить RTC по местному времени ПК")
    parser.add_argument("--test-writes", action="store_true",
                        help="Только для стенда: запись настроек, включая код скорости 4")
    args = parser.parse_args()
    if not 1 <= args.slave <= 247:
        parser.error("--slave must be in 1..247")
    client = ModbusSerialClient(port=args.port, baudrate=args.baud, timeout=1, retries=0)
    try:
        if not client.connect():
            raise OSError(f"Cannot open {args.port}")
        check(client, args.slave, args.test_writes, args.sync_clock)
    except (ModbusException, OSError, ValueError) as error:
        print(f"FAIL: {error}", file=sys.stderr)
        return 1
    finally:
        client.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
