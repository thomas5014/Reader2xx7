#!/usr/bin/env python3
"""Checks the compiled PSRAM bring-up for flash dependencies while QMI may be
in direct mode.

While psram_bringup() has interrupts masked (from `cpsid i` to the PRIMASK
restore) it drives QMI in direct mode for part of that window, and flash can't
be fetched through XIP then. This disassembles the ELF and, for that window:
  - follows every call / out-of-function branch (through linker veneers) and
    the functions they reach, recursively;
  - reports any code that isn't in SRAM, and any literal-pool word pointing
    into the flash window (const data such as strings or tables).
Exit status 0 only if nothing in the window depends on flash. Runs after every
firmware build (CMakeLists.txt POST_BUILD); a failure fails the build.

usage: check_psram_direct.py [build/rpr480_bare.elf] [--objdump arm-none-eabi-objdump]
"""
import re
import subprocess
import sys

SRAM = (0x20000000, 0x20082000)
# XIP windows that map flash (offset < 16 MB inside each 64 MB alias region).
XIP_ALIASES = (0x10000000, 0x14000000, 0x18000000, 0x1C000000)


def is_flash(addr):
    return any(base <= addr < base + 0x01000000 for base in XIP_ALIASES)


def in_sram(addr):
    return SRAM[0] <= addr < SRAM[1]


def load(elf, objdump):
    out = subprocess.run([objdump, "-d", "--no-show-raw-insn", elf], check=True, capture_output=True,
                         text=True).stdout
    funcs, starts, cur = {}, {}, None
    for line in out.splitlines():
        m = re.match(r"^([0-9a-f]{8}) <(.+)>:$", line)
        if m:
            cur = m.group(2)
            funcs[cur] = []
            starts[cur] = int(m.group(1), 16)
            continue
        m = re.match(r"^\s*([0-9a-f]+):\s+(.*)$", line)
        if m and cur:
            funcs[cur].append((int(m.group(1), 16), m.group(2).strip()))
    return funcs, starts


BRANCH = re.compile(r"^(bl|blx|b|b\.w|b\.n|beq|bne|bcs|bcc|bmi|bpl|bhi|bls|bge|blt|bgt|ble|cbz|cbnz)"
                    r"(\.w|\.n)?\s.*?\b([0-9a-f]{8}) <([^>+]+)(\+0x[0-9a-f]+)?>")
WORD = re.compile(r"^\.word\s+0x([0-9a-f]{8})")


def veneer_target(funcs, name):
    for _, ins in funcs.get(name, []):
        m = WORD.match(ins)
        if m:
            return int(m.group(1), 16) & ~1
    return None


def name_at(starts, addr):
    best = None
    for n, a in starts.items():
        if a <= addr and (best is None or a > starts[best]):
            best = n
    return best


class Checker:
    def __init__(self, funcs, starts):
        self.funcs, self.starts, self.seen, self.problems, self.reached = funcs, starts, set(), [], []

    def scan(self, insns, owner, path):
        for addr, ins in insns:
            m = WORD.match(ins)
            if m and is_flash(int(m.group(1), 16)):
                v = int(m.group(1), 16)
                self.problems.append(f"{path}: literal 0x{v:08x} at 0x{addr:08x} points into flash, nearest symbol "
                                     f"{name_at(self.starts, v & ~1)}")
            if re.match(r"^(blx|bx|mov\s+pc|ldr(\.w)?\s+pc)", ins) and not re.match(r"^bx\s+lr", ins):
                if not BRANCH.match(ins):
                    self.problems.append(f"{path}: indirect branch at 0x{addr:08x}: {ins}")
                    continue
            m = BRANCH.match(ins)
            if not m:
                continue
            target, sym = int(m.group(3), 16), m.group(4)
            if sym == owner:
                continue   # branch inside the same function
            self.follow(sym, target, path)

    def follow(self, sym, target, path):
        if not in_sram(target):
            self.problems.append(f"{path} -> {sym} at 0x{target:08x}: not in SRAM")
            return
        if sym.endswith("_veneer"):
            real = veneer_target(self.funcs, sym)
            if real is not None and not in_sram(real):
                self.problems.append(f"{path} -> {sym} -> 0x{real:08x} "
                                     f"({name_at(self.starts, real)}): veneer into flash")
                return
            if real is not None:
                sym, target = name_at(self.starts, real), real
        if sym in self.seen:
            return
        self.seen.add(sym)
        self.reached.append(f"{sym} @0x{target:08x}")
        self.scan(self.funcs.get(sym, []), sym, f"{path} -> {sym}")


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    objdump = "arm-none-eabi-objdump"
    if "--objdump" in sys.argv:
        objdump = sys.argv[sys.argv.index("--objdump") + 1]
        args = [a for a in args if a != objdump]
    elf = args[0] if args else "build/rpr480_bare.elf"
    funcs, starts = load(elf, objdump)

    root = "psram_bringup"
    if root not in funcs:
        sys.exit(f"{root} not found in {elf}")
    body = funcs[root]
    print(f"{root} @0x{starts[root]:08x} ({'SRAM' if in_sram(starts[root]) else 'NOT SRAM'})")
    lo = next((i for i, (_, ins) in enumerate(body) if ins.startswith("cpsid")), None)
    if lo is None:
        sys.exit("no `cpsid i` in psram_bringup: interrupt-masked window not found")
    # every PRIMASK restore after the mask ends a path out of the window; the
    # window is everything from the mask to the last restore (covers early returns)
    his = [i for i, (_, ins) in enumerate(body) if i > lo and ins.startswith("msr") and "PRIMASK" in ins]
    if not his:
        sys.exit("no PRIMASK restore after `cpsid i`")
    window = body[lo:his[-1] + 1]
    print(f"interrupt-masked window: 0x{window[0][0]:08x}..0x{window[-1][0]:08x} "
          f"({len(window)} instructions, {len(his)} restore point(s))")

    c = Checker(funcs, starts)
    c.seen.add(root)
    c.scan(window, root, root + "[masked]")
    for r in c.reached:
        print("  reaches", r)
    if c.problems:
        print(f"FLASH DEPENDENCIES in the masked window ({len(c.problems)}):")
        for p in c.problems:
            print("  " + p)
        return 1
    print("OK: nothing in the masked window fetches code or literal data from flash")
    return 0


if __name__ == "__main__":
    sys.exit(main())
