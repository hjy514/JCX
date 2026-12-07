"""YAML route loading and geometry helpers without ROS dependencies."""

import math
from dataclasses import dataclass, replace
from typing import Iterable, List, Mapping, Sequence

import yaml


GEAR_NEUTRAL = 0
GEAR_FORWARD = 1
GEAR_REVERSE = 2
GEAR_NAMES = {
    "neutral": GEAR_NEUTRAL,
    "n": GEAR_NEUTRAL,
    "forward": GEAR_FORWARD,
    "f": GEAR_FORWARD,
    "reverse": GEAR_REVERSE,
    "r": GEAR_REVERSE,
}


class RouteError(ValueError):
    """Raised when a route file is unsafe or internally inconsistent."""


@dataclass(frozen=True)
class RouteWaypoint:
    x: float
    y: float
    speed_kph: float
    gear: int
    stop: bool = False
    yaw: float = 0.0
    curvature: float = 0.0


@dataclass(frozen=True)
class RouteDefinition:
    frame_id: str
    loop: bool
    spacing_m: float
    waypoints: Sequence[RouteWaypoint]


def normalize_angle(angle: float) -> float:
    return (float(angle) + math.pi) % (2.0 * math.pi) - math.pi


def _finite_float(value, field_name: str) -> float:
    try:
        result = float(value)
    except (TypeError, ValueError) as error:
        raise RouteError("{} must be numeric".format(field_name)) from error
    if not math.isfinite(result):
        raise RouteError("{} must be finite".format(field_name))
    return result


def _parse_gear(value) -> int:
    if isinstance(value, str):
        key = value.strip().lower()
        if key in GEAR_NAMES:
            return GEAR_NAMES[key]
    try:
        gear = int(value)
    except (TypeError, ValueError) as error:
        raise RouteError("gear must be forward or reverse") from error
    if gear not in (GEAR_FORWARD, GEAR_REVERSE):
        raise RouteError("route gear must be forward or reverse")
    return gear


def _read_mapping(path: str) -> Mapping:
    try:
        with open(path, "r", encoding="utf-8") as stream:
            document = yaml.safe_load(stream) or {}
    except (OSError, yaml.YAMLError) as error:
        raise RouteError("cannot read route {}: {}".format(path, error)) from error
    if not isinstance(document, Mapping):
        raise RouteError("route document must be a mapping")
    return document


def load_route(path: str) -> RouteDefinition:
    """Load, validate, resample and annotate a route YAML file."""
    document = _read_mapping(path)
    frame_id = str(document.get("frame_id", "map")).strip()
    if not frame_id:
        raise RouteError("frame_id must not be empty")
    loop = bool(document.get("loop", False))
    spacing_m = _finite_float(document.get("spacing_m", 0.5), "spacing_m")
    default_speed = _finite_float(
        document.get("default_speed_kph", 1.5), "default_speed_kph"
    )
    if spacing_m <= 0.0:
        raise RouteError("spacing_m must be positive")
    if default_speed <= 0.0:
        raise RouteError("default_speed_kph must be positive")
    default_gear = _parse_gear(document.get("default_gear", "forward"))

    raw_waypoints = document.get("waypoints")
    if not isinstance(raw_waypoints, list) or len(raw_waypoints) < 2:
        raise RouteError("waypoints must contain at least two entries")

    waypoints = []
    for index, raw in enumerate(raw_waypoints):
        if not isinstance(raw, Mapping):
            raise RouteError("waypoint {} must be a mapping".format(index))
        speed = _finite_float(
            raw.get("speed_kph", default_speed),
            "waypoint {} speed_kph".format(index),
        )
        if speed < 0.0:
            raise RouteError("waypoint speed must be non-negative")
        waypoints.append(
            RouteWaypoint(
                x=_finite_float(raw.get("x"), "waypoint {} x".format(index)),
                y=_finite_float(raw.get("y"), "waypoint {} y".format(index)),
                speed_kph=speed,
                gear=_parse_gear(raw.get("gear", default_gear)),
                stop=bool(raw.get("stop", False)),
            )
        )

    gears = {point.gear for point in waypoints}
    if len(gears) != 1:
        raise RouteError(
            "the first controller version accepts one gear per route; "
            "split forward and reverse motion into separate routes"
        )
    if any(point.stop for point in waypoints[:-1]):
        raise RouteError(
            "the first controller version only accepts a stop at the route end"
        )
    if loop and any(point.stop for point in waypoints):
        raise RouteError("a loop route cannot contain a stop point")

    if not loop and bool(document.get("stop_at_end", True)):
        waypoints[-1] = replace(waypoints[-1], stop=True, speed_kph=0.0)

    dense = resample_route(waypoints, spacing_m)
    annotated = annotate_geometry(dense, loop=loop)
    return RouteDefinition(frame_id, loop, spacing_m, annotated)


def resample_route(
    waypoints: Sequence[RouteWaypoint], spacing_m: float
) -> List[RouteWaypoint]:
    """Linearly resample route segments while retaining endpoint semantics."""
    if len(waypoints) < 2:
        raise RouteError("at least two waypoints are required")
    spacing = _finite_float(spacing_m, "spacing_m")
    if spacing <= 0.0:
        raise RouteError("spacing_m must be positive")

    result = [waypoints[0]]
    for start, end in zip(waypoints[:-1], waypoints[1:]):
        if start.gear != end.gear:
            raise RouteError("gear changes inside one route are not supported")
        distance = math.hypot(end.x - start.x, end.y - start.y)
        if distance < 1.0e-6:
            if end.stop:
                result[-1] = end
            continue
        steps = max(1, int(math.ceil(distance / spacing)))
        for step in range(1, steps + 1):
            ratio = float(step) / float(steps)
            # A zero-speed stop endpoint is a discrete stop marker. Do not
            # interpolate it across the whole final segment, otherwise the
            # command can fall below the chassis controller's speed deadband
            # before the vehicle enters the goal tolerance. The trajectory
            # controller performs its own bounded terminal slowdown.
            if end.stop and step < steps:
                speed_kph = start.speed_kph
            else:
                speed_kph = (
                    start.speed_kph
                    + ratio * (end.speed_kph - start.speed_kph)
                )
            result.append(
                RouteWaypoint(
                    x=start.x + ratio * (end.x - start.x),
                    y=start.y + ratio * (end.y - start.y),
                    speed_kph=speed_kph,
                    gear=start.gear,
                    stop=end.stop and step == steps,
                )
            )
    if len(result) < 2:
        raise RouteError("route has no non-zero-length segment")
    return result


def annotate_geometry(
    points: Sequence[RouteWaypoint], loop: bool = False
) -> List[RouteWaypoint]:
    """Compute body yaw and signed path curvature for every route point."""
    if len(points) < 2:
        raise RouteError("at least two route points are required")
    annotated = []
    count = len(points)
    for index, point in enumerate(points):
        if loop:
            previous = points[(index - 1) % count]
            following = points[(index + 1) % count]
        else:
            previous = points[max(0, index - 1)]
            following = points[min(count - 1, index + 1)]
        travel_yaw = math.atan2(following.y - previous.y, following.x - previous.x)
        body_yaw = travel_yaw
        if point.gear == GEAR_REVERSE:
            body_yaw = normalize_angle(travel_yaw + math.pi)
        curvature = _signed_curvature(previous, point, following)
        annotated.append(
            replace(point, yaw=body_yaw, curvature=curvature)
        )
    return annotated


def _signed_curvature(a: RouteWaypoint, b: RouteWaypoint, c: RouteWaypoint) -> float:
    ab = math.hypot(b.x - a.x, b.y - a.y)
    bc = math.hypot(c.x - b.x, c.y - b.y)
    ac = math.hypot(c.x - a.x, c.y - a.y)
    denominator = ab * bc * ac
    if denominator < 1.0e-9:
        return 0.0
    cross = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)
    return 2.0 * cross / denominator


def route_length(points: Iterable[RouteWaypoint]) -> float:
    items = list(points)
    return sum(
        math.hypot(second.x - first.x, second.y - first.y)
        for first, second in zip(items[:-1], items[1:])
    )
