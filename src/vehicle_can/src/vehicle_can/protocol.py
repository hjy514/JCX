"""CAN signal extraction that does not depend on ROS."""

from dataclasses import dataclass
from typing import Any, Dict, Iterable, Mapping, Optional, Tuple

import yaml


class ProtocolError(ValueError):
    """Raised when the vehicle protocol file is invalid."""


def _as_int(value: Any) -> int:
    if isinstance(value, str):
        return int(value, 0)
    return int(value)


def _extract_little_endian(data: bytes, start_bit: int, length: int) -> int:
    raw = int.from_bytes(data, byteorder="little", signed=False)
    return (raw >> start_bit) & ((1 << length) - 1)


def _extract_big_endian(data: bytes, start_bit: int, length: int) -> int:
    """Extract a DBC/Motorola signal whose start bit is its most significant bit."""
    value = 0
    bit = start_bit
    for _ in range(length):
        byte_index = bit // 8
        bit_index = bit % 8
        if byte_index >= len(data):
            raise ProtocolError("signal exceeds CAN payload")
        value = (value << 1) | ((data[byte_index] >> bit_index) & 1)
        bit = bit + 15 if bit_index == 0 else bit - 1
    return value


def _piecewise(raw: int, sections: Iterable[Mapping[str, Any]]) -> float:
    """Apply cumulative factors, e.g. 0..100 * .1, next 100 * .2."""
    result = 0.0
    lower = 0
    for section in sections:
        upper = _as_int(section["raw_until"])
        factor = float(section["factor"])
        if upper <= lower:
            raise ProtocolError("piecewise raw_until values must increase")
        used = max(0, min(raw, upper) - lower)
        result += used * factor
        lower = upper
        if raw <= upper:
            return result
    if raw > lower:
        raise ProtocolError(f"raw value {raw} is outside piecewise ranges")
    return result


@dataclass(frozen=True)
class DecodedSignal:
    name: str
    role: Optional[str]
    value: Any
    unit: str
    period_ms: Optional[float]


class Protocol:
    """Validated collection of frames loaded from ``vehicle.yaml``."""

    def __init__(self, document: Mapping[str, Any]):
        frames = document.get("frames")
        if not isinstance(frames, Mapping) or not frames:
            raise ProtocolError("'frames' must be a non-empty mapping")

        self.frames: Dict[Tuple[Optional[str], int], Dict[str, Any]] = {}
        for frame_name, frame in frames.items():
            if not isinstance(frame, Mapping):
                raise ProtocolError(f"frame {frame_name!r} must be a mapping")
            frame_id = _as_int(frame["id"])
            channel_value = frame.get("channel")
            channel = (
                str(channel_value).strip()
                if channel_value is not None
                else None
            )
            if channel == "":
                raise ProtocolError(f"frame {frame_name!r} has an empty channel")
            frame_key = (channel, frame_id)
            if frame_key in self.frames:
                location = f" on {channel}" if channel is not None else ""
                raise ProtocolError(f"duplicate CAN id 0x{frame_id:X}{location}")
            signals = frame.get("signals")
            if not isinstance(signals, Mapping) or not signals:
                raise ProtocolError(f"frame {frame_name!r} has no signals")
            copied = dict(frame)
            copied["name"] = frame_name
            copied["id"] = frame_id
            copied["channel"] = channel
            self.frames[frame_key] = copied

    @classmethod
    def from_file(cls, path: str) -> "Protocol":
        with open(path, "r", encoding="utf-8") as stream:
            document = yaml.safe_load(stream)
        if not isinstance(document, Mapping):
            raise ProtocolError("protocol root must be a mapping")
        return cls(document)

    def decode(
        self,
        frame_id: int,
        data: bytes,
        is_extended: Optional[bool] = None,
        channel: Optional[str] = None,
    ) -> Dict[str, DecodedSignal]:
        # A channel-specific definition takes precedence. Definitions without
        # ``channel`` continue to match frames from every bus.
        frame = self.frames.get((channel, frame_id))
        if frame is None:
            frame = self.frames.get((None, frame_id))
        if frame is None:
            return {}
        if is_extended is not None and bool(frame.get("extended", False)) != is_extended:
            return {}

        decoded: Dict[str, DecodedSignal] = {}
        for name, signal in frame["signals"].items():
            start = _as_int(signal["start_bit"])
            length = _as_int(signal["length"])
            if length <= 0 or start < 0:
                raise ProtocolError(f"invalid bit range for signal {name!r}")
            order = signal.get("byte_order", "little_endian")
            if order == "little_endian":
                raw = _extract_little_endian(data, start, length)
            elif order == "big_endian":
                raw = _extract_big_endian(data, start, length)
            else:
                raise ProtocolError(f"unsupported byte_order {order!r}")

            signed = bool(signal.get("signed", False))
            ones_complement = bool(signal.get("ones_complement", False))
            if signed and ones_complement:
                raise ProtocolError(
                    f"signal {name!r} cannot be signed and ones_complement"
                )
            if ones_complement and raw & (1 << (length - 1)):
                raw = -((~raw) & ((1 << length) - 1))
            elif signed and raw & (1 << (length - 1)):
                raw -= 1 << length

            if "choices" in signal:
                choices = {_as_int(key): value for key, value in signal["choices"].items()}
                value = choices.get(raw, f"UNKNOWN({raw})")
            elif "piecewise" in signal:
                value = _piecewise(raw, signal["piecewise"])
                value += float(signal.get("offset", 0.0))
            else:
                value = raw * float(signal.get("factor", 1.0))
                value += float(signal.get("offset", 0.0))

            decoded[name] = DecodedSignal(
                name=name,
                role=signal.get("role"),
                value=value,
                unit=str(signal.get("unit", "")),
                period_ms=(
                    float(frame["period_ms"])
                    if frame.get("period_ms") is not None
                    else None
                ),
            )
        return decoded
