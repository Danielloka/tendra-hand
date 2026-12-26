"""Tests for tendra.tip_update with a fake STM32 ROM bootloader: right data, safe order, refuses wrong files, and a tip that
can be updated again after a power cut at any moment."""

import importlib.util
from pathlib import Path

import pytest
from tendra.tip_update import (
    APP,
    FLASH,
    PAGE,
    Rom,
    UpdateError,
    alive,
    ask_boot,
    connect,
    old_rom,
    update,
)

FW = Path(__file__).resolve().parents[2] / "firmware"
_s = importlib.util.spec_from_file_location("tip_image", FW / "tools/tip_image.py")
tip_image = importlib.util.module_from_spec(_s)
_s.loader.exec_module(tip_image)


def program(start, n, k):
    table = (0x20002000).to_bytes(4, "little") + (start + 0xC1).to_bytes(4, "little")
    return table + bytes(0xB8) + bytes((i * k) % 251 for i in range(n))


STUB = program(FLASH, 900, 3)
IMAGE, NEWER = (tip_image.image(STUB, program(APP, 3820, k)) for k in (1, 7))


def starts(flash):
    """What the chip does at power-up: 'rom' (empty chip), 'stub' (waits for an update), 'app', or 'LOCKED'."""
    if flash[:8] == b"\xff" * 8:
        return "rom"
    if flash[:PAGE] != IMAGE[:PAGE]:
        return "LOCKED"
    n = int.from_bytes(flash[PAGE + 0x20 : PAGE + 0x24], "little")
    app = bytes(flash[PAGE : PAGE + n])
    blank = app[:0x1C] + bytes(12) + app[0x28:]
    try:
        return "app" if n > 0xC0 and tip_image.seal(blank) == app else "stub"
    except ValueError:
        return "stub"


class FakeRom:
    """Speaks AN3155. `die_after` = number of flash steps (page erases, writes) before the power is cut, the last one half done."""

    def __init__(self, die_after=None, flash=b""):
        self.flash = bytearray(flash.ljust(65536, b"\xff"))
        self.out, self.state, self.addr, self.left, self.running = b"", None, 0, die_after, False
        self.broken = set()  # half-written flash words: assume that the ROM hangs when it reads one

    def step(self, a, new):
        if self.left == 0:  # half of it changed, the rest did not
            self.flash[a : a + len(new) // 2] = new[: len(new) // 2]
            if new != b"\xff" * PAGE:
                self.broken.add((a + len(new) // 2) // 8 * 8)
            raise ConnectionError("power cut")
        self.left = None if self.left is None else self.left - 1
        self.flash[a : a + len(new)] = new
        if new == b"\xff" * PAGE:
            self.broken -= set(range(a, a + PAGE))

    def read(self, n):
        r, self.out = self.out[:n], self.out[n:]
        return r

    def write(self, d):
        ack = b"\x79"
        x = 0
        for b in d:
            x ^= b
        if self.state is None:
            if (
                d == b"\x7f"
            ):  # in sync already: the first one is half a command, the second one completes it wrongly
                self.half = not getattr(self, "half", False)
                self.out = b"" if self.half else b"\x1f"
                return
            assert d[0] ^ d[1] == 0xFF
            if d[0] == 0x02:
                self.out = ack + b"\x01\x04\x66" + ack
                return
            self.state, self.out = ("erase" if d[0] == 0x44 else "addr", d[0]), ack
            return
        kind, c = self.state
        if kind == "addr":
            assert x == 0
            self.addr, self.out = int.from_bytes(d[:4], "big") - FLASH, ack
            self.state = ("data", c)
            if c == 0x21:
                self.running, self.state = True, None
        elif kind == "erase":
            assert x == 0
            for i in range(2, len(d) - 1, 2):
                p = int.from_bytes(d[i : i + 2], "big")
                self.step(p * PAGE, b"\xff" * PAGE)
            self.state, self.out = None, ack
        elif c == 0x31:
            n = d[0] + 1
            assert x == 0 and n == len(d) - 2 and n % 8 == 0 and self.addr % 8 == 0
            assert self.flash[self.addr : self.addr + n] == b"\xff" * n, (
                "flash can only be written once"
            )
            self.step(self.addr, d[1:-1])
            self.state, self.out = None, ack
        else:
            if self.broken & set(range(self.addr // 8 * 8, self.addr + d[0] + 1)):
                raise TimeoutError("the ROM hangs on a half-written word")
            self.state, self.out = None, ack + bytes(self.flash[self.addr : self.addr + d[0] + 1])


def test_first_installation_and_update():
    f = FakeRom()
    update(connect(f), IMAGE)
    assert f.flash[: len(IMAGE)] == IMAGE and f.running and starts(f.flash) == "app"
    update(connect(f), NEWER)
    assert f.flash[: len(NEWER)] == NEWER and starts(f.flash) == "app"


def steps(flash):
    n = 0
    while True:
        f = FakeRom(n, flash)
        try:
            update(Rom(f), NEWER)
        except ConnectionError:
            yield f.flash
            n += 1
        else:
            return


def test_power_cut_at_any_moment_of_an_update_never_locks_the_tip():
    cuts = list(steps(IMAGE))
    assert len(cuts) > 15
    for flash in cuts:
        assert flash[:PAGE] == IMAGE[:PAGE] and starts(flash) in ("stub", "app")
        again = FakeRom(flash=bytes(flash))
        update(Rom(again), NEWER)
        assert again.flash[: len(NEWER)] == NEWER


def test_power_cut_during_the_first_installation():
    for flash in steps(b""):
        if (
            starts(flash) == "LOCKED"
        ):  # only if the very last 8 bytes were half written, on a board that is still open
            assert flash[8 : len(NEWER)] == NEWER[8:]
            continue
        again = FakeRom(flash=bytes(flash))
        update(Rom(again), NEWER)
        assert again.flash[: len(NEWER)] == NEWER


def test_retry_after_a_cut_installation_never_reads_a_half_written_word():
    n = retried = 0
    while True:
        f = FakeRom(n)
        try:
            update(Rom(f), IMAGE)
            break
        except ConnectionError:
            n += 1
        again = FakeRom(flash=bytes(f.flash))
        again.broken = set(f.broken)
        update(Rom(again), IMAGE, replace_stub=starts(f.flash) != "rom")
        assert again.flash[: len(IMAGE)] == IMAGE and not again.broken
        retried += any(b < PAGE for b in f.broken)
    assert retried == 9  # every write into page 0 was cut once


@pytest.mark.parametrize("bad", [b"not firmware", program(FLASH, 3820, 1), program(APP, 3820, 1),
                                 IMAGE[:-8], IMAGE[:3000] + b"\0" + IMAGE[3001:]])  # fmt: skip
def test_wrong_or_damaged_file_is_refused_before_anything_is_erased(bad):
    f = FakeRom(flash=IMAGE)
    with pytest.raises(UpdateError):
        update(Rom(f), bad)
    assert f.flash[: len(IMAGE)] == IMAGE


def test_an_interrupted_write_leaves_no_magic_word():
    """Then the stub never reads the half-written part."""
    for flash in list(steps(IMAGE))[3:-1]:
        assert flash[PAGE + 0x1C : PAGE + 0x20] != IMAGE[PAGE + 0x1C : PAGE + 0x20]


def test_unstable_reads_change_nothing():
    f = FakeRom(flash=IMAGE)
    real, n = f.read, iter(range(10**6))
    f.read = lambda k: bytes(k) if k == 256 and next(n) == 12 else real(k)
    with pytest.raises(UpdateError, match="two reads"):
        update(Rom(f), NEWER)
    assert f.flash[: len(IMAGE)] == IMAGE


def test_old_rom_is_reported():
    assert old_rom("tendra-tip 3.1 found=1F touch=1 rom=52") and old_rom("tendra-tip 3.1")
    assert not old_rom("tendra-tip 3.1 found=1F touch=1 rom=53")


def test_another_stub_is_never_replaced_by_accident():
    other = tip_image.image(program(FLASH, 900, 5), program(APP, 3820, 1))
    f = FakeRom(flash=other)
    with pytest.raises(UpdateError, match="boot stub"):
        update(Rom(f), IMAGE)
    assert f.flash[: len(other)] == other
    update(Rom(f), IMAGE, replace_stub=True)
    assert f.flash[: len(IMAGE)] == IMAGE


class Talk:
    """A port that answers with the given pieces, one per read."""

    def __init__(self, *pieces):
        self.pieces, self.sent = list(pieces), b""

    def write(self, d):
        self.sent += d

    def read(self, n):
        return self.pieces.pop(0) if self.pieces else b""


def test_answers_split_over_two_reads_are_understood():
    t = Talk(b"\xa5stream", b"\x01bo", b"ot\n")
    assert ask_boot(t, 5) and t.sent.startswith(b"XBOOT")
    assert alive(Talk(b"", b"xtendra-tip 3.1 fou", b"nd=1F\n")) == "tendra-tip 3.1 found=1F"
    ticks = iter(range(99))
    assert not ask_boot(Talk(), 5, clock=lambda: next(ticks))


def test_stream_data_is_not_taken_for_the_bootloader():
    assert connect(Talk(b"\x79", b"\x79", b"abc", b"d")) is None
    assert connect(Talk()) is None


def test_the_frozen_stub_and_the_constants_agree_with_the_firmware():
    stub = bytes.fromhex((FW / "src/fingertip_stub/stub.hex").read_text())
    assert 0xC0 < len(stub) <= PAGE and FLASH < int.from_bytes(stub[4:8], "little") < APP
    h = (FW / "src/fingertip/tip_boot.h").read_text(encoding="utf8")
    assert "kApp = 0x08000800" in h and f"kMagic = 0x{tip_image.MAGIC:08X}" in h
    assert "ORIGIN = 0x8000800,   LENGTH = 62K" in (FW / "src/fingertip/app.ld").read_text()
