"""
The single source of truth for command formats.

The gatekeeper uses parse_args to check and convert every command it receives, and the voice
input uses parse_voice (which calls parse_args) to tell if a transcript is a command.
To add a command: add its format to COMMANDS, then add a branch for it in the gatekeeper.
"""
import math
from collections.abc import Callable
from typing import Any

from constants import joint_names

# takes the typed argument and returns its converted value, or raises ValueError
Converter = Callable[[str], Any]


def number(s: str) -> float:
    n = float(s)
    if not math.isfinite(n): # float() accepts "nan" and "inf"
        raise ValueError(f"not a finite number: {s}")
    return n

def joint(s: str) -> str:
    if s not in joint_names:
        raise ValueError(f"unknown joint: {s}")
    return s

def word(expected: str) -> Converter:
    """Return a converter that only accepts one exact word."""
    def check(s: str) -> str:
        if s != expected:
            raise ValueError(f"expected '{expected}', got '{s}'")
        return s
    return check


# command -> list of allowed argument patterns (None means any arguments are allowed)
COMMANDS: dict[str, list[list[Converter]] | None] = {
    "raw": None,
    "start": [[]],
    "stop": [[]],
    "home": [[]],
    "get_angles": [[]],
    "get_locks": [[]],
    "check_current": [[]],
    "calc_cur_coord": [[]],
    "gc": [[], [word("send_current")]],
    "ch_port": [[int, int]],
    "speed": [[joint, number]],
    "lock": [[joint]],
    "unlock": [[joint]],
    "move": [[number] * 4],
    "move_linear": [[number] * 4],
    "grab": [[number] * 5],
    "drop": [[number] * 5],
    # one entry per joint, ex: "e 10" or "e 10 abs"
    **{name: [[number], [number, word("abs")]] for name in joint_names},
}

# too risky to trigger from a misheard word
VOICE_BLOCKED: set[str] = {"raw", "ch_port"}


def parse_args(cmd: str, args: list[str]) -> list[Any]:
    """Return args converted to their real types, or raise ValueError if the format is invalid."""
    if cmd not in COMMANDS:
        raise ValueError("Unrecognized command: " + cmd)
    patterns = COMMANDS[cmd]
    if patterns is None:
        return args
    for pattern in patterns:
        if len(pattern) == len(args):
            try:
                return [convert(arg) for convert, arg in zip(pattern, args)]
            except ValueError:
                pass # another pattern might still match
    raise ValueError("Invalid " + cmd + " args: " + str(args))


def parse_voice(text: str) -> tuple[str, list[str]] | None:
    """Return (cmd, args) ready for the command queue, or None if text isn't exactly a valid command."""
    words = text.split()
    if not words or words[0] in VOICE_BLOCKED:
        return None
    cmd, args = words[0], words[1:]
    try:
        parse_args(cmd, args)
    except ValueError:
        return None
    return cmd, args
