"""Minimal KiCad S-expression reader/writer.

Nodes are Python lists. Strings that must be quoted in the output are wrapped in ``Q``;
bare atoms are plain ``str``; numbers are ``int``/``float``.
"""

from __future__ import annotations

import re
from typing import Any

_TOK = re.compile(r'\s*(?:(\()|(\))|"((?:[^"\\]|\\.)*)"|([^\s()"]+))')


class Q(str):
    """A string that is written quoted."""


def parse(text: str) -> list:
    stack: list[list] = [[]]
    for m in _TOK.finditer(text):
        lp, rp, qs, atom = m.groups()
        if lp:
            stack.append([])
        elif rp:
            node = stack.pop()
            stack[-1].append(node)
        elif qs is not None:
            stack[-1].append(Q(qs.replace('\\"', '"').replace("\\\\", "\\")))
        elif atom is not None:
            stack[-1].append(atom)
    return stack[0][0]


def find(node: list, key: str) -> list[list]:
    return [c for c in node if isinstance(c, list) and c and c[0] == key]


def get(node: list, key: str):
    r = find(node, key)
    return r[0] if r else None


def val(node: list, key: str, default=None):
    r = get(node, key)
    return r[1] if r is not None and len(r) > 1 else default


def num(x: float) -> str:
    s = f"{x:.4f}".rstrip("0").rstrip(".")
    return "0" if s in ("-0", "") else s


def _atom(a: Any) -> str:
    if isinstance(a, Q):
        return '"' + a.replace("\\", "\\\\").replace('"', '\\"').replace("\n", "\\n") + '"'
    if isinstance(a, bool):
        return "yes" if a else "no"
    if isinstance(a, (int, float)):
        return num(float(a))
    return str(a)


def dumps(node: Any, indent: int = 0) -> str:
    if not isinstance(node, list):
        return _atom(node)
    pad = "  " * indent
    has_list = any(isinstance(c, list) for c in node)
    if not has_list:
        return pad + "(" + " ".join(_atom(c) for c in node) + ")"
    # keep short leaf children inline when the node is small
    head = [c for c in node if not isinstance(c, list)]
    out = pad + "(" + " ".join(_atom(c) for c in head)
    for c in node:
        if isinstance(c, list):
            out += "\n" + dumps(c, indent + 1)
    return out + "\n" + pad + ")"
