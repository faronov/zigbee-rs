#!/usr/bin/env python3
"""Static stack gate for the ZRHP NCP images (ESP32 RISC-V esp-hal, Cortex-M).

Reuses the prologue/call-graph analysis of ``tools/mac-footprint.py`` and
checks one linked ELF against a reviewed arguments file::

    tools/esp32-ncp-stack-gate.py ELF @tools/esp32-ncp-stack-gate.args
    tools/esp32-ncp-stack-gate.py ELF @tools/cc26x2-ncp-stack-gate.args
    tools/esp32-ncp-stack-gate.py ELF @tools/cc26x2-router-stack-gate.args

The main stack is the RAM between ``--stack-low`` and ``--stack-top``
(symbols). esp-hal (the defaults): all RAM above ``.bss`` and ``.noinit``,
``_stack_end_cpu0`` .. ``_stack_start_cpu0``; its stack guard word sits
``--guard`` bytes above the low end and a data watchpoint faults on a write
to it, so the usable stack ends there. cortex-m-rt: ``_stack_end`` ..
``_stack_start`` above ``__euninit``, no guard (``--guard 0``).

Checks:

* layout: ``--stack-low`` is at or above every ``--data-end`` symbol
  (default ``_bss_end``, and ``_noinit_end`` when present) and below
  ``--stack-top``;
* budget: the worst task path (``--entry``, normally ``main``: the
  composition steps and the executor's root future are direct calls; with
  several ``--entry`` the depths add up, for an executor that reaches its
  task's poll through a pointer) plus the worst indirectly reached
  task-context function (``--task-extra``, e.g. the ``log::Log`` sink every
  ``log!`` reaches through ``dyn Log``) plus the interrupt budget leaves at
  least ``--min-gap`` bytes of the usable stack;
* interrupts: a higher-priority interrupt nests (esp-hal re-enables
  interrupts while a handler runs; the Cortex-M NVIC preempts by priority).
  Every ``--irq-handler`` match (each an interrupt source that occurs at
  most once on the stack) is summed, each with one trap frame
  (``--trap-frame``: the hardware exception frame on Cortex-M) and the
  dispatcher (``--irq-dispatch``, none on Cortex-M), plus the worst
  ``--irq-callback`` (functions the handlers reach through pointers, e.g.
  radio completion callbacks);
* frames: no function frame exceeds ``--max-frame`` unless listed in
  ``--frame-allow SYMBOL=CAP`` (exact demangled name without hash), and no
  function has a stack adjustment the prologue analysis cannot bound unless
  listed in ``--dynamic-allow REGEX`` (the trap entry's overflow stack
  switch);
* chains: every ``--chain-budget NAME=REGEX=BYTES`` holds (worst depth of
  any function matching REGEX), so a regression of a reviewed path fails.

The checks above are a direct-call bound: indirect calls other than the
named extras are not followed. ``--resolve-indirect`` (Thumb images)
additionally resolves each indirect call site to the function pointers in
the vtables and function-pointer literals its function loads (literal pools
and ``movw``/``movt`` pairs), as ``tools/tlsr8258-stack-report.py`` does on
TC32; this covers ``dyn Future::poll`` of ``await_out_of_line!``. The
resolved bound is reported with its path and its unresolved sites, and
``--resolved-max`` caps it (a reviewed regression ceiling). It
over-approximates (every vtable a function loads is a target of every one
of its indirect sites) and still misses pointers stored elsewhere.

Neither is a whole-program proof. Hardware stack paint stays the
authoritative runtime evidence.
"""

from __future__ import annotations

import argparse
import importlib.util
import re
import struct
import sys
from dataclasses import dataclass
from pathlib import Path

TOOLS = Path(__file__).resolve().parent


def _load_footprint():
    spec = importlib.util.spec_from_file_location("mac_footprint", TOOLS / "mac-footprint.py")
    module = importlib.util.module_from_spec(spec)
    sys.modules["mac_footprint"] = module
    spec.loader.exec_module(module)
    return module


footprint = _load_footprint()

# esp-hal: the data that must end below the stack; `_noinit_end` only when
# the image has a `.noinit` section.
DEFAULT_DATA_END = (("_bss_end", True), ("_noinit_end", False))


def plain(name: str) -> str:
    """Demangled name without the trailing ``::h<hash>``."""
    return re.sub(r"::h[0-9a-f]{16}$", "", name)


@dataclass
class Report:
    failures: list[str]
    lines: list[str]


def _int(text: str) -> int:
    return int(text, 0)


def _pair(text: str) -> tuple[str, int]:
    name, _, value = text.rpartition("=")
    if not name:
        raise argparse.ArgumentTypeError(f"expected NAME=BYTES, got {text!r}")
    return name, int(value, 0)


def _chain(text: str) -> tuple[str, re.Pattern, int]:
    name, _, rest = text.partition("=")
    pattern, _, value = rest.rpartition("=")
    if not name or not pattern:
        raise argparse.ArgumentTypeError(f"expected NAME=REGEX=BYTES, got {text!r}")
    return name, re.compile(pattern), int(value, 0)


def parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0],
                                fromfile_prefix_chars="@")
    p.convert_arg_line_to_args = lambda line: (
        [] if not line.strip() or line.lstrip().startswith("#") else [line.strip()])
    p.add_argument("elf", nargs="?", type=Path)
    p.add_argument("--disassembly", type=Path,
                   help="use this llvm-objdump -d -C listing instead of the ELF's")
    p.add_argument("--stack-low", default="_stack_end_cpu0",
                   help="symbol at the stack's low end")
    p.add_argument("--stack-top", default="_stack_start_cpu0",
                   help="symbol at the stack's top (initial stack pointer)")
    p.add_argument("--data-end", action="append", default=[],
                   help="symbol ending RAM data that must stay below the stack "
                        "(default: _bss_end, and _noinit_end when present)")
    p.add_argument("--guard", type=_int, required=True,
                   help="bytes above the stack's low end that hold the guard word")
    p.add_argument("--min-gap", type=_int, required=True)
    p.add_argument("--max-frame", type=_int, required=True)
    p.add_argument("--entry", type=re.compile, action="append", required=True,
                   help="task root; several entries add up (executor -> task poll)")
    p.add_argument("--task-extra", type=re.compile, action="append", default=[])
    p.add_argument("--trap-frame", type=_int, required=True)
    p.add_argument("--irq-dispatch", type=re.compile,
                   help="software interrupt dispatcher (none on Cortex-M)")
    p.add_argument("--irq-handler", type=re.compile, required=True)
    p.add_argument("--irq-callback", type=re.compile, action="append", default=[])
    p.add_argument("--frame-allow", type=_pair, action="append", default=[])
    p.add_argument("--dynamic-allow", type=re.compile, action="append", default=[])
    p.add_argument("--chain-budget", type=_chain, action="append", default=[])
    p.add_argument("--resolve-indirect", action="store_true",
                   help="also report the bound with indirect calls resolved from "
                        "vtable/function-pointer literals (Thumb)")
    p.add_argument("--resolved-max", type=_int,
                   help="reviewed ceiling of the resolved bound (task + extra + irq)")
    p.add_argument("--resolved-min-gap", type=_int,
                   help="the resolved bound must also fit the stack with this many "
                        "bytes to spare")
    return p


def data_end_symbols(args) -> tuple[tuple[str, bool], ...]:
    """``(symbol, required)`` pairs that must end below the stack."""
    if args.data_end:
        return tuple((name, True) for name in args.data_end)
    return DEFAULT_DATA_END


def read_symbols(elf: Path, wanted: set[str]) -> dict[str, int]:
    symbols = {}
    for line in footprint.run("llvm-nm", elf).splitlines():
        parts = line.split()
        if len(parts) == 3 and parts[2] in wanted:
            symbols[parts[2]] = int(parts[0], 16)
    return symbols


def wanted_symbols(args) -> set[str]:
    return {args.stack_low, args.stack_top} | {name for name, _ in data_end_symbols(args)}


def check_layout(args, symbols: dict[str, int], report: Report) -> int:
    """Usable stack bytes (0 when the layout is unusable)."""
    required = [args.stack_low, args.stack_top] + [
        name for name, needed in data_end_symbols(args) if needed]
    missing = [name for name in required if name not in symbols]
    if missing:
        report.failures.append(f"layout: missing symbols {', '.join(missing)}")
        return 0
    low, top = symbols[args.stack_low], symbols[args.stack_top]
    ends = {name: symbols[name] for name, _ in data_end_symbols(args) if name in symbols}
    data_end = max(ends.values())
    usable = top - low - args.guard
    report.lines.append(
        f"layout: stack 0x{low:08x}..0x{top:08x} ({top - low} B, {usable} B above the "
        f"{args.guard} B guard), RAM data end 0x{data_end:08x}")
    for name, end in sorted(ends.items()):
        if end > low:
            section = {"_bss_end": ".bss", "_noinit_end": ".noinit"}.get(name, name)
            report.failures.append(f"layout: {section} overlap the stack")
    if usable <= 0:
        report.failures.append("layout: no usable stack")
        return 0
    return usable


class ElfWords:
    """Reads 32-bit words of the allocated PROGBITS sections of an ELF32-LE."""

    def __init__(self, data: bytes):
        if data[:4] != b"\x7fELF" or data[4] != 1 or data[5] != 1:
            raise SystemExit("--resolve-indirect needs a 32-bit little-endian ELF")
        (shoff,) = struct.unpack_from("<I", data, 0x20)
        shentsize, shnum = struct.unpack_from("<HH", data, 0x2E)
        self.data = data
        self.sections = []
        for index in range(shnum):
            _name, kind, flags, addr, offset, size = struct.unpack_from(
                "<IIIIII", data, shoff + index * shentsize)
            if kind == 1 and flags & 2:  # SHT_PROGBITS, SHF_ALLOC
                self.sections.append((addr, offset, size))

    def __call__(self, address: int) -> int | None:
        for addr, offset, size in self.sections:
            if addr <= address and address + 4 <= addr + size:
                return struct.unpack_from("<I", self.data, offset + address - addr)[0]
        return None


MOV_IMM_RE = re.compile(r"^\s*(r\d+|ip|lr),\s*#(0x[0-9a-f]+|\d+)")


def function_literals(disasm: str, read_word) -> dict[int, set[int]]:
    """Constants each function loads: PC-relative literal-pool words and
    ``movw``/``movt`` pairs (Thumb-2)."""
    literals: dict[int, set[int]] = {}
    current = None
    low: dict[str, int] = {}
    for line in disasm.splitlines():
        m = footprint.FUNC_RE.match(line)
        if m and not m.group(2).startswith((".L", "$")):
            current = int(m.group(1), 16)
            literals.setdefault(current, set())
            low = {}
            continue
        if current is None:
            continue
        m = footprint.INSN_RE.match(line)
        if not m:
            continue
        mnemonic, operands = m.group(2).lower(), m.group(3)
        literal = footprint.LITERAL_ADDR_RE.search(operands)
        if mnemonic.startswith("ldr") and literal:
            value = read_word(int(literal.group(1), 16))
            if value is not None:
                literals[current].add(value)
            continue
        imm = MOV_IMM_RE.match(operands)
        if mnemonic in ("movw", "movw.w") and imm:
            low[imm.group(1)] = int(imm.group(2), 0) & 0xFFFF
        elif mnemonic == "movt" and imm and imm.group(1) in low:
            literals[current].add((int(imm.group(2), 0) & 0xFFFF) << 16 | low[imm.group(1)])
    return literals


def resolve_indirect(funcs: dict, disasm: str, read_word) -> dict[int, int]:
    """Add each function's vtable/function-pointer literals as callees of its
    indirect call sites. Returns ``{function: unresolved site count}``."""
    starts = set(funcs)

    def pointer(word: int | None) -> int | None:
        if word is None:
            return None
        target = word & ~1  # Thumb function pointers carry bit 0
        return target if target in starts and target else None

    def targets(value: int) -> list[int]:
        direct = pointer(value)
        if direct is not None:
            return [direct]
        found, address = [], value
        for index in range(32):
            word = read_word(address)
            if word is None:
                break
            if index >= 3 and (word == 0 or pointer(word) is not None):
                size, align = read_word(address + 4), read_word(address + 8)
                if size is not None and size < 0x10000 and align in (1, 2, 4, 8, 16):
                    break  # the next Rust vtable header: drop, size, align
            target = pointer(word)
            if target is not None:
                found.append(target)
            elif word >= 0x10000:
                break
            address += 4
        return found

    unresolved = {}
    for address, values in function_literals(disasm, read_word).items():
        func = funcs.get(address)
        if func is None or not func.indirect:
            continue
        callees = {t for value in values for t in targets(value)} - {address}
        if callees:
            func.calls |= callees
        else:
            unresolved[address] = func.indirect
    return unresolved


class Graph:
    """Call graph with worst depths, and the gate's budget arithmetic."""

    def __init__(self, funcs: dict):
        self.funcs = funcs
        self.depth, self.best_child, _recursive = footprint.stack_depths(funcs)

    def matches(self, pattern: re.Pattern) -> list[int]:
        return [a for a, f in self.funcs.items() if pattern.search(plain(f.name))]

    def worst(self, pattern: re.Pattern) -> tuple[int, int | None]:
        found = self.matches(pattern)
        if not found:
            return 0, None
        address = max(found, key=lambda a: self.depth[a])
        return self.depth[address], address

    def path(self, address: int | None) -> str:
        names, seen = [], set()
        while address is not None and address not in seen and len(names) < 24:
            seen.add(address)
            func = self.funcs[address]
            names.append(f"{footprint.short(plain(func.name))}[{func.frame}]")
            address = self.best_child.get(address)
        return " -> ".join(names)

    def reaches(self, root: int | None, target: int | None) -> bool:
        if root is None or target is None:
            return False
        seen, todo = {root}, [root]
        while todo:
            node = self.funcs[todo.pop()]
            for callee in node.calls | node.tails:
                if callee == target:
                    return True
                if callee in self.funcs and callee not in seen:
                    seen.add(callee)
                    todo.append(callee)
        return False

    def budget(self, args) -> dict:
        # A later entry adds its depth unless the first entry already reaches
        # it (directly, or through a resolved indirect call).
        entries = [self.worst(p) for p in args.entry]
        entries = entries[:1] + [e for e in entries[1:]
                                 if not self.reaches(entries[0][1], e[1])]
        extra = max((self.worst(p)[0] for p in args.task_extra), default=0)
        dispatch = self.worst(args.irq_dispatch)[0] if args.irq_dispatch else 0
        handlers = sorted(self.matches(args.irq_handler), key=lambda a: -self.depth[a])
        callback = max((self.worst(p)[0] for p in args.irq_callback), default=0)
        irq = sum(args.trap_frame + dispatch + self.depth[a] for a in handlers) + callback
        task = sum(value for value, _ in entries)
        return {"entries": entries, "task": task, "extra": extra, "dispatch": dispatch,
                "handlers": handlers, "callback": callback, "irq": irq,
                "total": task + extra + irq}


def check_graph(args, disasm: str, stack_bytes: int, report: Report,
                read_word=None) -> None:
    graph = Graph(footprint.build_call_graph(disasm))

    def require(pattern: re.Pattern | None, what: str) -> None:
        if pattern is not None and not graph.matches(pattern):
            report.failures.append(f"graph: no function matches {what} {pattern.pattern!r}")

    for pattern in args.entry:
        require(pattern, "--entry")
    for pattern in args.task_extra:
        require(pattern, "--task-extra")
    require(args.irq_dispatch, "--irq-dispatch")
    require(args.irq_handler, "--irq-handler")

    b = graph.budget(args)
    gap = stack_bytes - b["total"]
    report.lines.append(f"budget: task {b['task']} + task extra {b['extra']} + irq {b['irq']} "
                        f"= {b['total']} B of {stack_bytes} B (gap {gap} B, min {args.min_gap} B)")
    report.lines.append("  task path: " + " => ".join(graph.path(at) for _, at in b["entries"]))
    report.lines.append(
        f"  irq: {len(b['handlers'])} nestable handler(s) x (trap {args.trap_frame} + dispatch "
        f"{b['dispatch']}) + callback {b['callback']}: " + ", ".join(
            f"{footprint.short(plain(graph.funcs[a].name))}[{graph.depth[a]}]"
            for a in b["handlers"]))
    if gap < args.min_gap:
        report.failures.append(f"budget: gap {gap} B below the {args.min_gap} B minimum")

    allowed = dict(args.frame_allow)
    seen_allowed = set()
    for func in graph.funcs.values():
        name = plain(func.name)
        if func.dynamic and not any(p.search(name) for p in args.dynamic_allow):
            report.failures.append(f"frame: {footprint.short(name)} has a stack adjustment "
                                   f"the analysis cannot bound (counted {func.frame} B)")
        if name in allowed:
            seen_allowed.add(name)
            if func.frame > allowed[name]:
                report.failures.append(f"frame: {footprint.short(name)} is {func.frame} B, "
                                       f"reviewed cap {allowed[name]} B")
        elif func.frame > args.max_frame:
            report.failures.append(f"frame: {footprint.short(name)} is {func.frame} B "
                                   f"(> --max-frame {args.max_frame} B)")
    for name in sorted(set(allowed) - seen_allowed):
        report.lines.append(f"  note: --frame-allow {footprint.short(name)} is not in this image")

    for name, pattern, budget in args.chain_budget:
        value, address = graph.worst(pattern)
        if address is None:
            report.failures.append(f"graph: no function matches chain {name} {pattern.pattern!r}")
            continue
        status = "ok" if value <= budget else "OVER"
        report.lines.append(f"chain {name}: {value} B (budget {budget} B) {status}")
        if value > budget:
            report.failures.append(f"chain {name}: {value} B over its {budget} B budget: "
                                   f"{graph.path(address)}")

    if args.resolve_indirect or args.resolved_max is not None or args.resolved_min_gap is not None:
        if read_word is None:
            report.failures.append("resolved: no ELF words to resolve indirect calls")
            return
        funcs = footprint.build_call_graph(disasm)
        unresolved = resolve_indirect(funcs, disasm, read_word)
        resolved = Graph(funcs)
        r = resolved.budget(args)
        report.lines.append(
            f"resolved: task {r['task']} + task extra {r['extra']} + irq {r['irq']} = "
            f"{r['total']} B of {stack_bytes} B (gap {stack_bytes - r['total']} B); "
            f"{len(unresolved)} function(s) keep unresolved indirect sites")
        report.lines.append("  resolved task path: " + " => ".join(
            resolved.path(at) for _, at in r["entries"]))
        if args.resolved_max is not None and r["total"] > args.resolved_max:
            report.failures.append(
                f"resolved: {r['total']} B over its reviewed {args.resolved_max} B ceiling")
        resolved_gap = stack_bytes - r["total"]
        if args.resolved_min_gap is not None and resolved_gap < args.resolved_min_gap:
            report.failures.append(
                f"resolved: gap {resolved_gap} B below the {args.resolved_min_gap} B minimum")


def run(args, symbols: dict[str, int], disasm: str, read_word=None) -> Report:
    report = Report([], [])
    stack_bytes = check_layout(args, symbols, report)
    check_graph(args, disasm, stack_bytes, report, read_word)
    return report


def main(argv: list[str] | None = None) -> int:
    args = parser().parse_args(argv)
    if args.elf is None:
        raise SystemExit("an ELF is required")
    disasm = (args.disassembly.read_text() if args.disassembly
              else footprint.run("llvm-objdump", args.elf, "-d", "-C", "--no-show-raw-insn"))
    read_word = (ElfWords(args.elf.read_bytes())
                 if args.resolve_indirect or args.resolved_max is not None else None)
    report = run(args, read_symbols(args.elf, wanted_symbols(args)), disasm, read_word)
    print(f"{args.elf.name}:")
    for line in report.lines:
        print(f"  {line}")
    for failure in report.failures:
        print(f"FAIL {failure}", file=sys.stderr)
    return 1 if report.failures else 0


if __name__ == "__main__":
    sys.exit(main())
