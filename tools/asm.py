#!/usr/bin/env python3
"""
PolyPIO Assembler & Disassembler

Supports all 8 PolyPIO 16-bit opcodes, labels, .sideset_bits directive,
`side <val>`, and `[<delay>]` suffixes on every instruction.
"""

from __future__ import annotations
import re
import sys
from pathlib import Path
from typing import Dict, List, Tuple

JMP_CONDS = {
    "": 0, "always": 0,
    "!x": 1, "x--": 2, "!y": 3, "y--": 4,
    "x!=y": 5, "pin": 6, "!osre": 7,
}
IN_SRCS = {
    "pins": 0, "x": 1, "y": 2, "null": 3,
    "isr": 4, "osr": 5, "crc": 6, "status": 7,
}
OUT_DSTS = {
    "pins": 0, "x": 1, "y": 2, "null": 3,
    "pindirs": 4, "pc": 5, "isr": 6,
}
MOV_DSTS = {
    "pins": 0, "x": 1, "y": 2, "pindirs": 3,
    "crc": 4, "pc": 5, "isr": 6, "osr": 7,
}
MOV_SRCS = {
    "pins": 0, "x": 1, "y": 2, "null": 3,
    "status": 4, "crc": 5, "isr": 6, "osr": 7,
}
SET_DSTS = {
    "pins": 0, "x": 1, "y": 2, "crc_ctrl": 3,
    "pindirs": 4, "x_add": 5, "x_hi": 6, "y_hi": 7,
}


def parse_int(tok: str) -> int:
    return int(tok, 0)


def _encode_ds(side: int, delay: int, sideset_bits: int, lineno: int) -> int:
    max_side = (1 << sideset_bits) - 1 if sideset_bits > 0 else 0
    delay_bits = 5 - sideset_bits
    max_delay = (1 << delay_bits) - 1
    if not (0 <= side <= max_side):
        raise ValueError(f"Line {lineno}: side value {side} out of range 0..{max_side}")
    if not (0 <= delay <= max_delay):
        raise ValueError(f"Line {lineno}: delay value {delay} out of range 0..{max_delay}")
    return ((side << delay_bits) | delay) & 0x1F


def _strip_comments_and_modifiers(line: str) -> Tuple[str, int, int]:
    # Strip ; or # comments
    line = re.split(r"[;#]", line, maxsplit=1)[0].strip()
    if not line:
        return "", 0, 0
    delay = 0
    side = 0
    m_delay = re.search(r"\[\s*([^\]]+)\s*\]\s*$", line)
    if m_delay:
        delay = parse_int(m_delay.group(1))
        line = line[:m_delay.start()].strip()
    m_side = re.search(r"\bside\s+(0[xXbB][0-9a-fA-F_]+|\d+)\s*$", line, flags=re.IGNORECASE)
    if m_side:
        side = parse_int(m_side.group(1))
        line = line[:m_side.start()].strip()
    return line, side, delay


def assemble(source: str) -> Tuple[List[int], Dict[str, int], int]:
    """Assemble PolyPIO assembly source -> (words, labels, sideset_bits)."""
    sideset_bits = 0
    labels: Dict[str, int] = {}
    items: List[Tuple[int, str, int, int]] = []  # (lineno, stmt, side, delay)

    pc = 0
    for lineno, raw in enumerate(source.splitlines(), start=1):
        stmt, side, delay = _strip_comments_and_modifiers(raw)
        if not stmt:
            continue

        # Handle directives
        if stmt.startswith("."):
            parts = stmt.split()
            dname = parts[0].lower()
            if dname == ".sideset_bits":
                sideset_bits = parse_int(parts[1])
                if not (0 <= sideset_bits <= 3):
                    raise ValueError(f"Line {lineno}: .sideset_bits must be 0..3")
            else:
                raise ValueError(f"Line {lineno}: unknown directive {dname}")
            continue

        # Handle labels (optionally followed by instruction on same line)
        while ":" in stmt:
            lbl, rest = stmt.split(":", 1)
            lbl = lbl.strip()
            if not re.match(r"^[A-Za-z_][A-Za-z0-9_]*$", lbl):
                raise ValueError(f"Line {lineno}: invalid label '{lbl}'")
            labels[lbl] = pc
            stmt = rest.strip()
        if not stmt:
            continue

        items.append((lineno, stmt, side, delay))
        pc += 1

    words: List[int] = []
    for lineno, stmt, side, delay in items:
        ds = _encode_ds(side, delay, sideset_bits, lineno)
        tokens = [t for t in re.split(r"[\s,]+", stmt) if t]
        mnem = tokens[0].lower()
        args = tokens[1:]

        if mnem == "nop":
            # mov y, y
            op, arg = 0b101, (2 << 5) | (0 << 3) | 2

        elif mnem == "jmp":
            op = 0b000
            if len(args) == 1:
                cond_tok, tgt_tok = "", args[0]
            elif len(args) == 2:
                cond_tok, tgt_tok = args[0].lower(), args[1]
            else:
                raise ValueError(f"Line {lineno}: invalid jmp syntax: {stmt}")
            if cond_tok not in JMP_CONDS:
                raise ValueError(f"Line {lineno}: unknown jmp condition '{cond_tok}'")
            tgt = labels[tgt_tok] if tgt_tok in labels else parse_int(tgt_tok)
            if not (0 <= tgt <= 31):
                raise ValueError(f"Line {lineno}: jmp target {tgt} out of range 0..31")
            arg = (JMP_CONDS[cond_tok] << 5) | tgt

        elif mnem == "wait":
            op = 0b001
            if len(args) < 3:
                raise ValueError(f"Line {lineno}: invalid wait syntax: {stmt}")
            pol_s = args[0].lower()
            src_s = args[1].lower()
            if pol_s in ("1", "high", "rise", "rising"):
                pol = 1
            elif pol_s in ("0", "low", "fall", "falling"):
                pol = 0
            else:
                raise ValueError(f"Line {lineno}: invalid wait polarity '{pol_s}'")
            idx = parse_int(args[2])
            if src_s in ("gpio", "pin"):
                arg = (pol << 7) | (0 << 5) | (idx & 0x0F)
            elif src_s == "irq":
                clr_bit = 1 if (len(args) >= 4 and args[3].lower() in ("clr", "clear")) else 0
                arg = (pol << 7) | (1 << 5) | (clr_bit << 4) | (idx & 0x03)
            elif src_s == "edge":
                arg = (pol << 7) | (2 << 5) | (idx & 0x01)
            elif src_s == "fifo":
                f_idx = 0 if args[2].lower() == "tx" else 1 if args[2].lower() == "rx" else idx
                arg = (pol << 7) | (3 << 5) | (f_idx & 0x01)
            else:
                raise ValueError(f"Line {lineno}: unknown wait source '{src_s}'")

        elif mnem == "in":
            op = 0b010
            if len(args) != 2:
                raise ValueError(f"Line {lineno}: invalid in syntax: {stmt}")
            src = args[0].lower()
            cnt = parse_int(args[1])
            if src not in IN_SRCS:
                raise ValueError(f"Line {lineno}: unknown in source '{src}'")
            if not (1 <= cnt <= 16):
                raise ValueError(f"Line {lineno}: in bit count must be 1..16")
            arg = (IN_SRCS[src] << 5) | (0 if cnt == 16 else cnt)

        elif mnem == "out":
            op = 0b011
            if len(args) != 2:
                raise ValueError(f"Line {lineno}: invalid out syntax: {stmt}")
            dst = args[0].lower()
            cnt = parse_int(args[1])
            if dst not in OUT_DSTS:
                raise ValueError(f"Line {lineno}: unknown out dst '{dst}'")
            if not (1 <= cnt <= 16):
                raise ValueError(f"Line {lineno}: out bit count must be 1..16")
            arg = (OUT_DSTS[dst] << 5) | (0 if cnt == 16 else cnt)

        elif mnem in ("push", "pull"):
            op = 0b100
            is_pull = 1 if mnem == "pull" else 0
            cond = 0
            blk = 1
            for a in args:
                al = a.lower()
                if al in ("iffull", "ifempty"):
                    cond = 1
                elif al == "block":
                    blk = 1
                elif al == "noblock":
                    blk = 0
                else:
                    raise ValueError(f"Line {lineno}: unknown {mnem} modifier '{a}'")
            arg = (is_pull << 7) | (cond << 6) | (blk << 5)

        elif mnem == "mov":
            op = 0b101
            if len(args) == 2:
                dst_s, mod_s, src_s = args[0].lower(), "", args[1].lower()
                if src_s.startswith(("!", "~")):
                    mod_s, src_s = "inv", src_s[1:]
            elif len(args) == 3:
                dst_s, mod_s, src_s = args[0].lower(), args[1].lower(), args[2].lower()
            else:
                raise ValueError(f"Line {lineno}: invalid mov syntax: {stmt}")
            mod_map = {"": 0, "inv": 1, "!": 1, "~": 1, "rev": 2, "swap": 3}
            if dst_s not in MOV_DSTS or src_s not in MOV_SRCS or mod_s not in mod_map:
                raise ValueError(f"Line {lineno}: invalid mov operands: {stmt}")
            arg = (MOV_DSTS[dst_s] << 5) | (mod_map[mod_s] << 3) | MOV_SRCS[src_s]

        elif mnem == "irq":
            op = 0b110
            clr_b = 0
            wait_b = 0
            rel_b = 0
            idx = None
            for a in args:
                al = a.lower()
                if al in ("clr", "clear"):
                    clr_b = 1
                elif al == "wait":
                    wait_b = 1
                elif al == "set":
                    clr_b = 0
                elif al == "rel":
                    rel_b = 1
                else:
                    idx = parse_int(al)
            if idx is None or not (0 <= idx <= 3):
                raise ValueError(f"Line {lineno}: irq index must be 0..3")
            arg = (clr_b << 7) | (wait_b << 6) | (rel_b << 5) | idx

        elif mnem == "set":
            op = 0b111
            if len(args) != 2:
                raise ValueError(f"Line {lineno}: invalid set syntax: {stmt}")
            dst = args[0].lower()
            val = parse_int(args[1])
            if dst not in SET_DSTS:
                raise ValueError(f"Line {lineno}: unknown set dst '{dst}'")
            if not (0 <= val <= 31):
                raise ValueError(f"Line {lineno}: set immediate {val} out of range 0..31")
            arg = (SET_DSTS[dst] << 5) | val

        else:
            raise ValueError(f"Line {lineno}: unknown mnemonic '{mnem}'")

        words.append(((op & 0x7) << 13) | (ds << 8) | (arg & 0xFF))

    return words, labels, sideset_bits


def main() -> None:
    if len(sys.argv) < 2:
        print("Usage: asm.py <program.pasm> [output.hex]", file=sys.stderr)
        sys.exit(1)
    src_path = Path(sys.argv[1])
    words, labels, sb = assemble(src_path.read_text())
    lines = [f"{w:04x}" for w in words]
    if len(sys.argv) >= 3:
        Path(sys.argv[2]).write_text("\n".join(lines) + "\n")
    else:
        print(f"# {src_path.name}: {len(words)} instructions, sideset_bits={sb}, labels={labels}")
        for idx, w in enumerate(words):
            print(f"{idx:02d}: 0x{w:04x}")


if __name__ == "__main__":
    main()
