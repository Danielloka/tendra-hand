"""Put new firmware into a closed fingertip over its own 4 wires (ST's ROM bootloader, AN3155).

    uv run python -m tendra.tip_update --port COM7 firmware/.pio/build/fingertip_v3/tip.bin

Don't press the pad meanwhile. If the update is interrupted, or the tip hangs: run it again with `--wait 30` and switch the
tip's power off and on while it waits. That always works: the first 2 KB of the chip hold a small boot stub that updates
never touch. It listens for this program at every power-up and starts the firmware only if its checksum is right.
"""

from __future__ import annotations

import argparse
import time
import zlib
from pathlib import Path

FLASH, PAGE, SIZE = 0x0800_0000, 2048, 64 * 1024
ACK, NACK = 0x79, 0x1F
APP = FLASH + PAGE  # firmware/src/fingertip/tip_boot.h
MAGIC = 0x33504954
CHIP = b"\x01\x04\x66"  # STM32G031


class UpdateError(RuntimeError):
    pass


def _xor(data: bytes) -> int:
    x = 0
    for b in data:
        x ^= b
    return x


class Rom:
    """The few bootloader commands we need. `port` is an open pyserial port (or a fake with read/write)."""

    def __init__(self, port) -> None:
        self.port = port

    def ack(self, what: str) -> None:
        r = self.port.read(1)
        if r != bytes([ACK]):
            raise UpdateError(
                f"{what}: {'refused' if r == bytes([NACK]) else f'no valid answer ({r!r})'}"
            )

    def cmd(self, c: int) -> None:
        self.port.write(bytes([c, c ^ 0xFF]))
        self.ack(f"command {c:#04x}")

    def sync(self) -> None:
        self.port.write(b"\x7f")
        r = self.port.read(1)
        if not r:  # already in sync: it takes 0x7F for half a command. The second one is then refused, which is an answer
            self.port.write(b"\x7f")
            r = self.port.read(1)
        if r not in (bytes([ACK]), bytes([NACK])):  # NACK = it was already in sync
            raise UpdateError(
                "the bootloader does not answer. Power the tip off and on, keep the pad free, try again"
            )

    def is_tip(self) -> bool:
        self.cmd(0x02)
        r = self.port.read(3)
        self.ack("chip type")
        return r == CHIP

    def address(self, a: int) -> None:
        b = a.to_bytes(4, "big")
        self.port.write(b + bytes([_xor(b)]))
        self.ack("address")

    def erase(self, pages: list[int]) -> None:
        self.cmd(0x44)
        b = (len(pages) - 1).to_bytes(2, "big") + b"".join(p.to_bytes(2, "big") for p in pages)
        self.port.write(b + bytes([_xor(b)]))
        self.ack("erase")

    def write(self, a: int, data: bytes) -> None:
        self.cmd(0x31)
        self.address(a)
        b = bytes([len(data) - 1]) + data
        self.port.write(b + bytes([_xor(b)]))
        self.ack(f"write {a:#x}")

    def read(self, a: int, n: int) -> bytes:
        self.cmd(0x11)
        self.address(a)
        self.port.write(bytes([n - 1, (n - 1) ^ 0xFF]))
        self.ack("read")
        return self.port.read(n)

    def go(self, a: int) -> None:
        self.cmd(0x21)
        self.address(a)


def check(image: bytes) -> None:
    """Only a tip.bin made by firmware/tools/tip_image.py passes: boot stub, then firmware with its checksum."""
    word = lambda a: int.from_bytes(image[a : a + 4], "little")
    app = image[PAGE:]
    ok = (
        PAGE + 0xC0 <= len(image) <= SIZE
        and all(word(a) >> 16 == 0x2000 for a in (0, PAGE))
        and FLASH < word(4) < APP < word(PAGE + 4) < FLASH + len(image)
        and len(app) % 8 == 0
        and (word(PAGE + 0x1C), word(PAGE + 0x20)) == (MAGIC, len(app))
        and word(PAGE + 0x24) == zlib.crc32(app[0x28:], zlib.crc32(app[:0x24]))
    )
    if not ok:
        raise UpdateError("this file is not fingertip firmware (use tip.bin, not firmware.bin)")


def _write(rom: Rom, start: int, data: bytes) -> None:
    """Last block first, so the start of the firmware (its magic word) comes last: cut off before that, it is never read."""
    blocks = [(start + i, data[i : i + 256]) for i in range(0, len(data), 256)][::-1]
    for a, b in blocks:
        rom.write(a, b)
    for a, b in blocks:
        if rom.read(a, len(b)) != b:
            raise UpdateError(f"wrong data at {a:#x}. Run the update again")


def _read_twice(rom: Rom, n: int) -> bytes:
    a, b = (b"".join(rom.read(FLASH + i, min(n, 256)) for i in range(0, n, 256)) for _ in "12")
    if a != b or len(a) != n:
        raise UpdateError("bad connection: two reads of the boot stub differ. Nothing was changed")
    return a


def update(rom: Rom, image: bytes, replace_stub: bool = False) -> None:
    check(image)
    stub, app = image[:PAGE], image[PAGE:]
    old = b""
    if not replace_stub:  # an interrupted installation can leave a half-written word: reading it may hang the ROM
        old = _read_twice(rom, 8)
        if old != b"\xff" * 8:  # not a new chip, and not one whose very first installation was cut off
            old = _read_twice(rom, PAGE)
    if old != stub and len(old) == PAGE:
        raise UpdateError(
            "this tip has another boot stub. Replacing it is the one step that can lock a closed tip: "
            "do it only on an open board, with --replace-stub"
        )
    if old != stub:
        print(
            "Installing the boot stub: keep the power on. If this is interrupted, repeat it with --replace-stub "
            "before the tip is closed, even if everything seems to work"
        )
    rom.erase(list(range(1, 1 - (-len(app) // PAGE))))
    _write(rom, APP, app)
    if (
        old != stub
    ):  # first 8 bytes last: until then the chip counts as empty and starts its ROM bootloader
        rom.erase([0])
        _write(rom, FLASH + 8, stub[8:256])
        _write(rom, FLASH + 256, stub[256:])
        _write(rom, FLASH, stub[:8])
    rom.go(FLASH)


def ask_boot(port, wait: float, clock=time.monotonic) -> bool:
    """Ask the running firmware or the boot stub to start the ROM bootloader, for up to `wait` seconds."""
    port.write(b"X")
    got, end = b"", clock() + wait
    while clock() < end:
        port.write(b"BOOT")
        got = (got + port.read(64))[-256:]
        if b"boot\n" in got:
            return True
    return False


def connect(port) -> Rom | None:
    """The ROM bootloader, if it is what's listening. First of all: 2 Mbaud data would confuse it."""
    rom = Rom(port)
    try:
        rom.sync()
        return rom if rom.is_tip() else None
    except UpdateError:
        return None


def alive(port, seconds: float = 3.0, clock=time.monotonic) -> str | None:
    """The new firmware's own answer to 'I'."""
    got, end = b"", clock() + seconds
    while clock() < end:
        port.write(b"I")
        got = (got + port.read(64))[-256:]
        at = got.find(b"tendra-tip")
        if at >= 0 and b"\n" in got[at:]:
            return got[at:].split(b"\n")[0].decode("ascii", "replace")
    return None


def old_rom(said: str) -> bool:
    """ST's bootloader before V5.3 hangs while PA3 (row R3) is low (AN2606). `said` has its version as rom=54."""
    v = said.partition("rom=")[2][:2]
    return not v.isdigit() or int(v) < 53


def main() -> None:
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("--port", required=True)
    ap.add_argument(
        "--wait",
        type=float,
        default=2.0,
        help="seconds to keep asking; switch the tip on meanwhile",
    )
    ap.add_argument(
        "--replace-stub", action="store_true", help="open boards only, never a closed tip"
    )
    ap.add_argument("image", type=Path)
    a = ap.parse_args()
    image = a.image.read_bytes()
    check(image)
    import serial

    def rom_port(timeout):
        return serial.Serial(a.port, 115200, parity=serial.PARITY_EVEN, timeout=timeout)

    def run(s) -> bool:
        rom = connect(s)
        if rom:
            s.timeout = 3
            update(rom, image, a.replace_stub)
        return rom is not None

    with rom_port(0.2) as s:
        s.reset_input_buffer()
        done = run(s)
    if not done:
        with serial.Serial(a.port, 2_000_000, timeout=0.01) as s:
            if not ask_boot(s, a.wait):
                raise SystemExit(
                    "The tip does not answer. Run again with --wait 30 and switch its power off and on meanwhile"
                )
        time.sleep(0.2)  # the tip waits for 50 ms of silence before it starts the bootloader
        with rom_port(0.5) as s:
            s.reset_input_buffer()
            if not run(s):
                raise SystemExit(
                    "The bootloader does not answer. Keep the pad free, switch the power off and on, try again"
                )
    with serial.Serial(a.port, 2_000_000, timeout=0.05) as s:
        said = alive(s)
    if not said:
        raise SystemExit(
            "Written and checked, but the new firmware is silent. Switch the power off and on"
        )
    print(f"{len(image)} bytes written and checked. Running: {said}")
    if old_rom(said):
        print(
            "WARNING: DO NOT CLOSE THIS TIP. Its ROM bootloader is older than 5.3: if grid row R3 is ever held low "
            "(a pressed pad, a short), the tip can't be updated any more"
        )


if __name__ == "__main__":
    main()
