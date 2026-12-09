"""What the simulated SG2 senses, from config/isaac/sensors.yaml, checked before Isaac starts.

Pure Python, imported by isaac/sensors.py under Isaac's interpreter, by robot.launch.py and by
tier-1 tests. It computes the RTX lidar profile (the OmniLidar attributes) and the 270 deg crop
filter from the YAML numbers, so the arithmetic is tested without a simulator. isaac/sensors.py
and robot.launch.py only apply what this returns.

Each lidar is simulated as a full turn and cropped in ROS (docs/decisions/0002-lidar-fov-crop.md):
Isaac Sim 6.2.0 publishes nothing from a rotary lidar whose valid azimuth window is narrower than
360 deg, NVIDIA's own SICK TiM781 profiles included (measured on this machine, 2026-12-08).

Deliberately not here: anything about cameras beyond the off switch (plan backlog 1).
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path

# A full turn: ROS2RtxLidarHelper then reports angle_min -180 deg and one beam per tick
# (OgnROS2RtxLidarHelper._calculate_rotary_scan_arc). verified on Isaac Sim 6.2.0; the beam
# direction convention is checked against the arena walls by test_scan_pipeline.
ROTATION_DIRECTION = "CCW"
CROP_FILTER_TYPE = "laser_filters/LaserScanAngularBoundsFilter"
RANGE_FILTER_TYPE = "laser_filters/LaserScanRangeFilter"


class SensorsError(ValueError):
    """sensors.yaml is malformed or does not fit the robot."""


@dataclass(frozen=True)
class LidarProfile:
    fov_deg: float  # of the cropped scan on Lidar.topic, centred on the link's +x
    resolution_deg: float
    range_min_m: float
    range_max_m: float
    rate_hz: int
    range_noise_m: float

    @property
    def ticks_per_rotation(self) -> int:
        """Beams in Isaac's full-turn scan."""
        return round(360.0 / self.resolution_deg)

    @property
    def firing_rate_hz(self) -> int:
        return self.ticks_per_rotation * self.rate_hz

    @property
    def cropped_beams(self) -> int:
        """Beams on Lidar.topic: both bounds inclusive."""
        return round(self.fov_deg / self.resolution_deg) + 1

    @property
    def crop_bounds_rad(self) -> tuple[float, float]:
        half = math.radians(self.fov_deg / 2)
        return -half, half


@dataclass(frozen=True)
class Lidar:
    name: str
    link: str
    isaac_topic: str  # full turn, published by Isaac
    topic: str  # cropped to the profile's fov by robot.launch.py
    profile: LidarProfile


@dataclass(frozen=True)
class Imu:
    link: str
    topic: str


@dataclass(frozen=True)
class Sensors:
    lidars: tuple[Lidar, ...]
    imu: Imu
    cameras_enabled: bool

    @property
    def links(self) -> tuple[str, ...]:
        return (*(lidar.link for lidar in self.lidars), self.imu.link)


def _mapping(where: str, value: object, keys: set[str]) -> dict:
    if not isinstance(value, dict):
        raise SensorsError(f"{where} must be a mapping")
    if set(value) != keys:
        raise SensorsError(f"{where}: keys must be {sorted(keys)}, got {sorted(value)}")
    return value


def _positive(where: str, value: object, integer: bool = False) -> float:
    ok_type = int if integer else int | float
    if isinstance(value, bool) or not isinstance(value, ok_type) or not math.isfinite(value):
        raise SensorsError(f"{where} must be a finite {'integer' if integer else 'number'}")
    if value <= 0:
        raise SensorsError(f"{where} must be > 0, got {value}")
    return value


def _name(where: str, value: object) -> str:
    if not isinstance(value, str) or not value:
        raise SensorsError(f"{where} must be a non-empty string")
    return value


def _topic(where: str, value: object) -> str:
    topic = _name(where, value)
    if not topic.startswith("/"):
        raise SensorsError(f"{where} must be an absolute topic name, got {topic!r}")
    return topic


def parse_profile(data: object) -> LidarProfile:
    keys = {"fov_deg", "resolution_deg", "range_min_m", "range_max_m", "rate_hz", "range_noise_m"}
    d = _mapping("lidar_profile", data, keys)
    p = LidarProfile(
        fov_deg=float(_positive("lidar_profile.fov_deg", d["fov_deg"])),
        resolution_deg=float(_positive("lidar_profile.resolution_deg", d["resolution_deg"])),
        range_min_m=float(_positive("lidar_profile.range_min_m", d["range_min_m"])),
        range_max_m=float(_positive("lidar_profile.range_max_m", d["range_max_m"])),
        rate_hz=int(_positive("lidar_profile.rate_hz", d["rate_hz"], integer=True)),
        range_noise_m=float(d["range_noise_m"]),
    )
    if p.fov_deg > 360.0:
        raise SensorsError("lidar_profile.fov_deg must be <= 360")
    if p.range_min_m >= p.range_max_m:
        raise SensorsError("lidar_profile.range_min_m must be < range_max_m")
    if not math.isfinite(p.range_noise_m) or p.range_noise_m < 0:
        raise SensorsError("lidar_profile.range_noise_m must be >= 0")
    ticks = 360.0 / p.resolution_deg
    if not math.isclose(ticks, round(ticks), abs_tol=1e-6):
        raise SensorsError(
            f"lidar_profile.resolution_deg {p.resolution_deg} is {ticks:.4f} ticks per rotation; "
            "the rotary model needs a whole number"
        )
    return p


def parse(data: object) -> Sensors:
    d = _mapping("sensors.yaml", data, {"lidar_profile", "lidars", "imu", "cameras"})
    profile = parse_profile(d["lidar_profile"])
    if not isinstance(d["lidars"], list) or not d["lidars"]:
        raise SensorsError("lidars must be a non-empty list")
    lidars = []
    for i, entry in enumerate(d["lidars"]):
        e = _mapping(f"lidars[{i}]", entry, {"name", "link", "isaac_topic", "topic"})
        lidars.append(
            Lidar(
                name=_name(f"lidars[{i}].name", e["name"]),
                link=_name(f"lidars[{i}].link", e["link"]),
                isaac_topic=_topic(f"lidars[{i}].isaac_topic", e["isaac_topic"]),
                topic=_topic(f"lidars[{i}].topic", e["topic"]),
                profile=profile,
            )
        )
    for field in ("name", "link", "isaac_topic", "topic"):
        values = [getattr(lidar, field) for lidar in lidars]
        if len(set(values)) != len(values):
            raise SensorsError(f"lidars: duplicate {field} in {values}")
    topics = [t for lidar in lidars for t in (lidar.isaac_topic, lidar.topic)]
    if len(set(topics)) != len(topics):
        raise SensorsError(f"lidars: a topic is used twice in {topics}")
    imu = _mapping("imu", d["imu"], {"link", "topic"})
    cameras = _mapping("cameras", d["cameras"], {"enabled"})
    if not isinstance(cameras["enabled"], bool):
        raise SensorsError("cameras.enabled must be true or false")
    return Sensors(
        lidars=tuple(lidars),
        imu=Imu(link=_name("imu.link", imu["link"]), topic=_topic("imu.topic", imu["topic"])),
        cameras_enabled=cameras["enabled"],
    )


def load(path: str | Path) -> Sensors:
    import yaml

    with open(path) as f:
        return parse(yaml.safe_load(f))


def check_links(sensors: Sensors, link_names: set[str]) -> None:
    """Every sensor sits on a link the robot has (and that robot_state_publisher publishes)."""
    missing = sorted(set(sensors.links) - link_names)
    if missing:
        raise SensorsError(f"sensor links not in the robot description: {missing}")


def crop_filter_params(p: LidarProfile) -> dict[str, object]:
    """scan_to_scan_filter_chain parameters: Isaac's full turn -> upstream's 270 deg scan.

    1. Keep [-fov/2, +fov/2], both ends included. laser_filters 2.0.10 drops a beam that sits
       exactly on a bound (measured: 719 beams, +/-134.625 deg), so the bounds are padded by half
       a beam: 721 beams, +/-135 deg.
    2. RTX reports "no return" as -1 (measured on Isaac Sim 6.2.0: 3-4 single-beam dropouts per
       cropped scan in test_arena). REP 117 already makes that invalid (< range_min); replacing
       it with +inf says "nothing within range", as Gazebo's lidar does.
    """
    lower, upper = p.crop_bounds_rad
    pad = math.radians(p.resolution_deg / 2)
    inf = float("inf")
    return {
        "filter1": {
            "name": "fov_crop",
            "type": CROP_FILTER_TYPE,
            "params": {"lower_angle": lower - pad, "upper_angle": upper + pad},
        },
        "filter2": {
            "name": "no_return_as_inf",
            "type": RANGE_FILTER_TYPE,
            "params": {
                "use_message_range_limits": True,
                "lower_replacement_value": inf,
                "upper_replacement_value": inf,
            },
        },
    }


def omni_lidar_attributes(p: LidarProfile) -> dict[str, object]:
    """OmniLidar attributes for a single-beam 2D rotary lidar scanning a full turn.

    One emitter at elevation 0 fired once per tick, as NVIDIA's single-channel rotary profiles
    do. Attribute names verified on Isaac Sim 6.2.0 (schema defaults read from a bare OmniLidar,
    isaacsim.sensors.rtx 15.17.5).
    """
    core = "omni:sensor:Core:"
    emitter = core + "emitterState:s001:"
    return {
        # Render ticks per sim second; must equal the scan rate or a scan spans several ticks.
        "omni:sensor:tickRate": float(p.rate_hz),
        core + "scanType": "ROTARY",
        core + "rotationDirection": ROTATION_DIRECTION,
        core + "rayType": "IDEALIZED",
        core + "accumulateOutputs": True,  # publish whole scans, not per-render-tick slices
        core + "scanRateBaseHz": p.rate_hz,
        core + "patternFiringRateHz": p.firing_rate_hz,
        core + "startAzimuthOffsetDeg": 0.0,
        core + "validStartAzimuthDeg": 0.0,  # a full turn (see the module docstring)
        core + "validEndAzimuthDeg": 360.0,
        core + "nearRangeM": p.range_min_m,
        core + "farRangeM": p.range_max_m,
        core + "rangeCount": 1,
        core + "rangesMinM": [p.range_min_m],
        core + "rangesMaxM": [p.range_max_m],
        core + "rangeAccuracyM": p.range_noise_m,
        core + "rangeResolutionM": 0.001,
        core + "maxReturns": 1,
        core + "azimuthErrorMean": 0.0,
        core + "azimuthErrorStd": 0.0,
        core + "elevationErrorMean": 0.0,
        core + "elevationErrorStd": 0.0,
        core + "numberOfEmitters": 1,
        core + "numberOfChannels": 1,
        emitter + "azimuthDeg": [0.0],
        emitter + "elevationDeg": [0.0],
        emitter + "vertOffsetM": [0.0],
        emitter + "horOffsetM": [0.0],
        emitter + "fireTimeNs": [0],
        emitter + "channelId": [1],
        emitter + "rangeId": [0],
    }
