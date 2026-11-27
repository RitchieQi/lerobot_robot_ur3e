import math
import time

import msgpack

PROTOCOL_VERSION = 1
DEFAULT_PORT = 7447

def action_key(prefix: str) -> str:
    return f"{prefix}/action"


def presence_key(prefix: str) -> str:
    return f"{prefix}/leader/alive"


def encode_action(seq: int, action: dict[str, float]) -> bytes:
    return msgpack.packb(
        {"v": PROTOCOL_VERSION, "seq": seq, "t": time.time(), "a": {k: float(v) for k, v in action.items()}}
    )


class MalformedMessage(ValueError):
    """A packet that is not a valid action message (wrong version, bad encoding, non-finite values)."""

def decode_action(payload: bytes) -> tuple[int, float, dict[str, float]]:
    try:
        msg = msgpack.unpackb(payload)
        if not isinstance(msg, dict) or msg.get("v") != PROTOCOL_VERSION:
            raise MalformedMessage(f"unsupported message (expected protocol v{PROTOCOL_VERSION})")
        seq, t, action = msg["seq"], msg["t"], msg["a"]
        if not isinstance(seq, int) or not isinstance(action, dict):
            raise MalformedMessage("malformed action message")
        out = {str(k): float(v) for k, v in action.items()}
        t = float(t)
    except MalformedMessage:
        raise
    except (ValueError, TypeError, KeyError, msgpack.UnpackException) as e:
        raise MalformedMessage(f"undecodable packet: {e}") from e
    if not all(math.isfinite(v) for v in out.values()):
        raise MalformedMessage("non-finite value in action message")
    return seq, t, out