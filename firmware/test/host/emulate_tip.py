"""Runs the real tip.bin in a small STM32G031 emulator: boot stub, checksum, update window, firmware start. ~10 s.

    uv run --no-project --with unicorn python firmware/test/host/emulate_tip.py firmware/.pio/build/fingertip_v3/tip.bin

It emulates the processor and just enough of the clock, timer, UART and ADC for the code to run. The sensors do not answer.
It cannot show electrical problems or what ST's ROM bootloader does; those need the first board.
"""

import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

from unicorn import (
    UC_ARCH_ARM,
    UC_HOOK_CODE,
    UC_HOOK_MEM_READ,
    UC_HOOK_MEM_UNMAPPED,
    UC_HOOK_MEM_WRITE,
    UC_MODE_MCLASS,
    UC_MODE_THUMB,
    Uc,
)
from unicorn.arm_const import (
    UC_ARM_REG_LR,
    UC_ARM_REG_MSP,
    UC_ARM_REG_PC,
    UC_ARM_REG_R0,
    UC_ARM_REG_R1,
    UC_ARM_REG_R2,
    UC_ARM_REG_R3,
    UC_ARM_REG_R12,
    UC_ARM_REG_XPSR,
    UC_CPU_ARM_CORTEX_M0,
)

FLASH, APP, ROM = 0x08000000, 0x08000800, 0x1FFF0000
RCC, UART, TIM2, DMA, ADC, GPIO = (
    0x40021000,
    0x40013800,
    0x40000000,
    0x40020000,
    0x40012400,
    0x50000000,
)
ROM_START, NMI_DONE = ROM + 0x100, ROM + 0x200
ECCR = 0x40022018
SAVED = (
    UC_ARM_REG_R0,
    UC_ARM_REG_R1,
    UC_ARM_REG_R2,
    UC_ARM_REG_R3,
    UC_ARM_REG_R12,
    UC_ARM_REG_LR,
    UC_ARM_REG_XPSR,
    UC_ARM_REG_MSP,
)


class Tip:
    def __init__(self, image: bytes, broken: int | None = None):
        """broken = address of a half-written flash word: reading it raises an NMI, as on the chip."""
        u = self.u = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        u.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M0)
        for base, size in (
            (FLASH, 0x10000),
            (0x20000000, 0x2000),
            (ROM, 0x10000),
            (0x40000000, 0x30000),
            (0x50000000, 0x2000),
            (0xE0000000, 0x10000),
        ):
            u.mem_map(base, size)
        u.mem_write(FLASH, image.ljust(0x10000, b"\xff"))
        u.mem_write(ROM, (0x20001000).to_bytes(4, "little") + (ROM_START + 1).to_bytes(4, "little"))
        u.mem_write(0x1FFF1FFE, b"\x54")
        u.mem_write(ROM_START, b"\xfe\xe7")  # ROM entry: stays here
        self.us, self.rx, self.tx, self.where, self.bad = 0.0, [], b"", None, None
        self.app_seen, self.app_us = False, 0
        self.nmi, self.nmis, self.saved = False, 0, None
        if broken is not None:
            u.hook_add(UC_HOOK_MEM_READ, self.ecc, begin=broken & ~7, end=broken | 7)
        u.mem_write(NMI_DONE, b"\xfe\xe7")
        u.hook_add(UC_HOOK_CODE, self.nmi_done, begin=NMI_DONE, end=NMI_DONE + 1)
        u.hook_add(UC_HOOK_MEM_READ, self.read, begin=0x40000000, end=0x50002000)
        u.hook_add(UC_HOOK_MEM_WRITE, self.write, begin=0x40000000, end=0x50002000)
        u.hook_add(UC_HOOK_MEM_UNMAPPED, self.unmapped)
        u.hook_add(UC_HOOK_CODE, self.at_rom, begin=ROM_START, end=ROM_START + 1)
        u.hook_add(
            UC_HOOK_CODE,
            self.at_app,
            begin=int.from_bytes(image[0x804:0x808], "little") & ~1,
            end=int.from_bytes(image[0x804:0x808], "little") & ~1,
        )
        table = u.mem_read(FLASH, 8)
        u.reg_write(UC_ARM_REG_MSP, int.from_bytes(table[:4], "little"))
        self.pc = int.from_bytes(table[4:], "little")

    def get(self, a):
        return int.from_bytes(self.u.mem_read(a, 4), "little")

    def set(self, a, v):
        self.u.mem_write(a, (v & 0xFFFFFFFF).to_bytes(4, "little"))

    def at_rom(self, u, *_):
        self.where = "rom"
        self.sp = u.reg_read(UC_ARM_REG_MSP)
        u.emu_stop()

    def ecc(self, u, *_):
        if self.again:  # stopping made the emulator repeat this read; on the chip it was finished before the NMI
            self.again = False
            return
        self.nmi = True
        self.set(ECCR, 1 << 31)
        u.emu_stop()

    def nmi_done(self, u, *_):
        u.emu_stop()

    def enter_nmi(self):
        self.nmi = False
        self.nmis += 1
        assert self.saved is None, "a second NMI inside the first"
        self.saved = self.pc, [self.u.reg_read(r) for r in SAVED]
        self.u.reg_write(UC_ARM_REG_MSP, self.saved[1][-1] - 32)
        self.u.reg_write(UC_ARM_REG_LR, NMI_DONE | 1)
        self.pc = self.get(FLASH + 8)

    def leave_nmi(self):
        assert self.flag_cleared, "the NMI would come again for ever"
        self.pc, regs = self.saved
        for r, v in zip(SAVED, regs, strict=True):
            self.u.reg_write(r, v)
        self.saved, self.flag_cleared, self.again = None, False, True

    flag_cleared = again = False

    def at_app(self, u, *_):
        self.app_seen = True
        self.app_sp = u.reg_read(UC_ARM_REG_MSP)
        self.app_us = self.us

    def unmapped(self, u, access, a, *_):
        self.bad = f"access to {a:#x} at pc {u.reg_read(UC_ARM_REG_PC):#x}"
        return False

    def read(self, u, access, a, size, value, _):
        a &= ~3
        if a == RCC:  # oscillator and PLL are ready as soon as they are on
            v = self.get(a) & ~((1 << 10) | (1 << 25))
            self.set(a, v | (v >> 8 & 1) << 10 | (v >> 24 & 1) << 25)
        elif a == RCC + 8:
            v = self.get(a) & ~0x38
            self.set(a, v | (v & 7) << 3)
        elif (
            a == TIM2 + 0x24
        ):  # every look at the clock costs some time; bigger steps make long waits quick
            self.us += 5
            self.set(a, int(self.us))
        elif a == UART + 0x1C:
            self.us += 5  # the idle loop looks only here
            due = bool(self.rx) and self.rx[0][0] <= self.us
            self.set(a, 0xC0 | due << 5)
        elif a == UART + 0x24:
            self.set(a, self.rx.pop(0)[1] if self.rx and self.rx[0][0] <= self.us else 0)
        elif a == ADC:
            self.set(a, 0x2001 | 1)  # ready, channels accepted
        elif a == ADC + 8:
            self.set(a, self.get(a) & ~0x80000000)  # calibration done
        elif a in (GPIO + 0x10, GPIO + 0x410, GPIO + 0x810):
            self.set(a, 0xFFFF)

    def write(self, u, access, a, size, value, _):
        if a == ECCR and value >> 31:
            self.flag_cleared = True
        elif a == UART + 0x28:
            self.tx += bytes([value & 0xFF])
        elif a == DMA + 0x1C and value & 1:  # channel 2 = UART out
            n, src = self.get(DMA + 0x20), self.get(DMA + 0x28)
            self.tx += bytes(u.mem_read(src, n))
            u.mem_write(DMA + 0x20, bytes(4))

    def run(self, until_us):
        looks, before = 0, -1
        while self.us < until_us and self.where is None:
            looks = looks + 1 if self.us == before else 0
            before = self.us
            assert looks < 60, f"stuck near {self.pc:#x}"
            self.u.emu_start(self.pc | 1, 0xFFFFFFFE, count=200_000)
            self.pc = self.u.reg_read(UC_ARM_REG_PC)
            if self.bad:
                raise SystemExit(self.bad)
            if self.pc & ~1 == NMI_DONE:
                self.leave_nmi()
            elif self.nmi:
                self.enter_nmi()
        return self


MS = 1000


def boot(at):
    return [(at + 5 * i, c) for i, c in enumerate(b"BOOT")]


def starts(good):
    t = Tip(good)
    t.rx = [(300 * MS, ord("I"))]
    t.run(400 * MS)
    sp = int.from_bytes(good[0x800:0x804], "little")
    assert t.app_seen and t.app_sp == sp and 100 * MS <= t.app_us, "the firmware did not start"
    assert b"tendra-tip 3.1" in t.tx and b"rom=54" in t.tx, t.tx
    return f"good image: firmware starts after {t.app_us / 1000:.0f} ms (emulated), says {t.tx.split(bytes([10]))[0].decode()}"


def update_running(good):
    t = Tip(good)
    t.rx = boot(300 * MS)
    t.run(2_000 * MS)
    assert t.where == "rom" and t.tx.endswith(b"boot\n") and t.sp == 0x20001000, (t.where, t.tx)
    return "BOOT to the running firmware: ROM bootloader"


def update_window(good):
    t = Tip(good)
    t.rx = boot(50 * MS)
    t.run(2_000 * MS)
    assert t.where == "rom" and t.tx == b"boot\n" and not t.app_seen
    return "BOOT in the first 100 ms: ROM bootloader, firmware never ran"


def refused(good, name, at):
    bad = bytearray(good)
    if at is None:
        bad = bytearray(good[:2048])  # cut off right after the erase
    else:
        bad[at] ^= 1
    t = Tip(bytes(bad).ljust(4096, b"\xff")).run(400 * MS)
    assert not t.app_seen and t.where is None and not t.tx, name
    t.rx = boot(int(t.us) + 100 * MS)
    t.run(t.us + 1_500 * MS)
    assert t.where == "rom" and t.tx == b"boot\n" and not t.app_seen, name
    return f"{name}: firmware refused, still updatable"


def half_written(good, at):
    t = Tip(good, broken=FLASH + at).run(400 * MS)
    assert t.nmis and not t.app_seen and not t.tx
    t.rx = boot(int(t.us) + 100 * MS)
    t.run(t.us + 1_500 * MS)
    assert t.where == "rom" and t.tx == b"boot\n" and not t.app_seen
    return (
        f"half-written word at {at:#x}: {t.nmis} NMIs survived, firmware refused, still updatable"
    )


def main():
    good = Path(sys.argv[1]).read_bytes()
    damage = {
        "one wrong bit": 4000,
        "wrong length": 0x821,
        "wrong checksum": 0x826,
        "no firmware": None,
    }
    with ProcessPoolExecutor(2) as pool:  # two: the owner's machine is small
        jobs = [pool.submit(f, good) for f in (starts, update_running, update_window)]
        jobs += [pool.submit(refused, good, *d) for d in damage.items()]
        jobs += [pool.submit(half_written, good, at) for at in (0x81C, 4000)]
        for j in jobs:
            print(j.result())
    print("all ok")


if __name__ == "__main__":
    main()
