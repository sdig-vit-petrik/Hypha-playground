#!/usr/bin/env python3
"""Converts the ROS_* logging macros of a C++ file into HYPHA_LOG_* calls, in place.

usage: rosout_to_hypha_log.py <file>...

ROS_DEBUG(fmt, args), ROS_DEBUG_NAMED("name", fmt, args), ROS_WARN_THROTTLE(period, fmt, args) and
the same for INFO, ERROR and FATAL become HYPHA_LOG_<LEVEL>(fmt, args) (HYPHA_LOG_<LEVEL>_THROTTLE
for the throttled ones). The printf conversions of the format (%d %u %ld %zu %s %f %g %.3f %5.2f %x)
become the `{}` of its fmt-style replacement, `.c_str()` is dropped from the arguments, and a `{` or
`}` of the text is doubled. ROS_ASSERT, the _STREAM forms and _ONCE are left for the reader: the
script lists them.
"""
import re
import sys

LEVELS = {"DEBUG": "DEBUG", "INFO": "INFO", "WARN": "WARN", "ERROR": "ERROR", "FATAL": "FATAL"}
CALL = re.compile(r"\bROS_(DEBUG|INFO|WARN|ERROR|FATAL)(_NAMED|_THROTTLE|_THROTTLE_NAMED|_ONCE|_STREAM|_COND)?\s*\(")


def split_args(text):
    """The top-level arguments of the text between the parentheses of a call."""
    args, depth, current, i, quote = [], 0, "", 0, None
    while i < len(text):
        c = text[i]
        if quote:
            current += c
            if c == "\\":
                current += text[i + 1]
                i += 1
            elif c == quote:
                quote = None
        elif c in "\"'":
            quote = c
            current += c
        elif c in "([{":
            depth += 1
            current += c
        elif c in ")]}":
            depth -= 1
            current += c
        elif c == "," and depth == 0:
            args.append(current)
            current = ""
        else:
            current += c
        i += 1
    args.append(current)
    return args


def matching(text, start):
    """The index of the parenthesis that closes the one at @p start."""
    depth, i, quote = 0, start, None
    while i < len(text):
        c = text[i]
        if quote:
            if c == "\\":
                i += 1
            elif c == quote:
                quote = None
        elif c in "\"'":
            quote = c
        elif c == "(":
            depth += 1
        elif c == ")":
            depth -= 1
            if depth == 0:
                return i
        i += 1
    raise ValueError("unbalanced")


SPEC = re.compile(r"%(?P<flags>[-+ 0#]*)(?P<width>\d*)(?:\.(?P<prec>\d+))?(?:hh|h|ll|l|z|j|t|L)?(?P<conv>[diuoxXfFeEgGsc%])")


def convert_literal(literal):
    """One string literal, with its quotes."""
    body = literal[1:-1]
    body = body.replace("{", "{{").replace("}", "}}")

    def spec(m):
        conv = m.group("conv")
        if conv == "%":
            return "%"
        width, prec = m.group("width") or "", m.group("prec")
        fmt = ""
        if conv in "xX":
            fmt = conv
        if conv in "feEgG":
            fmt = (f".{prec}" if prec else "") + ("f" if conv in "fF" else "")
        if width:
            fmt = width + fmt
        if conv in "feEgG" and not prec and conv in "eEgG":
            fmt = width
        return "{" + (":" + fmt if fmt else "") + "}"

    return '"' + SPEC.sub(spec, body) + '"'


def convert_call(match, text):
    level, kind = match.group(1), match.group(2) or ""
    open_paren = match.end() - 1
    close = matching(text, open_paren)
    args = split_args(text[open_paren + 1 : close])
    if kind in ("_STREAM", "_ONCE", "_COND"):
        return None
    throttle = "THROTTLE" in kind
    named = "NAMED" in kind
    head = []
    rest = [a.strip() for a in args]
    if throttle:
        head.append(rest.pop(0))
    if named:
        rest.pop(0)
    # the format is the run of string literals at the front of what is left
    literals = []
    while rest and re.fullmatch(r'"(?:[^"\\]|\\.)*"(?:\s*"(?:[^"\\]|\\.)*")*', rest[0], re.S):
        literals.append(rest.pop(0))
        break
    if not literals:
        return None
    fmt = re.sub(r'"\s*"', '', literals[0]) if False else literals[0]
    parts = re.findall(r'"(?:[^"\\]|\\.)*"', fmt, re.S)
    converted = " ".join(convert_literal(p) for p in parts)
    values = [re.sub(r"\.c_str\(\)\s*$", "", a) for a in rest]
    macro = "HYPHA_LOG_" + level + ("_THROTTLE" if throttle else "")
    inner = ", ".join(head + [converted] + values)
    return macro + "(" + inner + ")", close


def convert(text):
    out, pos, left = [], 0, []
    for match in CALL.finditer(text):
        if match.start() < pos:
            continue
        result = convert_call(match, text)
        if result is None:
            line = text.count("\n", 0, match.start()) + 1
            left.append((line, text[match.start() : match.start() + 60].replace("\n", " ")))
            continue
        replacement, close = result
        out.append(text[pos : match.start()])
        out.append(replacement)
        pos = close + 1
    out.append(text[pos:])
    return "".join(out), left


for path in sys.argv[1:]:
    source = open(path).read()
    converted, left = convert(source)
    open(path, "w").write(converted)
    for line, snippet in left:
        print(f"{path}:{line}: left for the reader: {snippet}")
