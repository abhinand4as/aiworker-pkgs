"""sensors.yaml fits the robot, and the lidar profile arithmetic gives the scan upstream specifies.

Upstream's Gazebo lidars (ffw_sg2_follower.gazebo.xacro): 270 deg, 720 samples, 0.05-20 m,
10 Hz, gaussian noise 0.01 m, frames lidar_{l,r}_link, topics scan_left/scan_right. Isaac scans a
full turn and laser_filters crops it (ADR-0002), so the profile is checked on both sides of the
crop. The merged /scan's angle_increment in robot.launch.py must equal the per-lidar resolution.
"""

from __future__ import annotations

import copy
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml

from ffw_isaac_bringup import description, robot_spec as spec, sensors_spec


@pytest.fixture(scope="module")
def raw(pkg_src: Path) -> dict:
    return yaml.safe_load((pkg_src / "config" / "isaac" / "sensors.yaml").read_text())


@pytest.fixture(scope="module")
def sensors(raw: dict) -> sensors_spec.Sensors:
    return sensors_spec.parse(raw)


def test_links_exist_in_rsp_urdf(sensors: sensors_spec.Sensors, upstream_urdf: str) -> None:
    root = ET.fromstring(description.for_rsp(upstream_urdf))
    links = {link.get("name") for link in root.iter("link")}
    sensors_spec.check_links(sensors, links)
    assert tuple(lidar.link for lidar in sensors.lidars) == spec.LIDAR_LINKS
    assert sensors.imu.link == spec.IMU_LINK


def test_matches_upstream_gazebo(sensors: sensors_spec.Sensors) -> None:
    assert {lidar.topic for lidar in sensors.lidars} == {"/scan_left", "/scan_right"}
    p = sensors.lidars[0].profile
    assert (p.fov_deg, p.resolution_deg, p.range_min_m, p.range_max_m, p.rate_hz) == (
        270.0,
        0.375,  # Gazebo: 720 samples over 270 deg inclusive = 0.3755 deg
        0.05,
        20.0,
        10,
    )
    assert p.range_noise_m == 0.01
    assert sensors.imu.topic == "/imu"
    assert sensors.cameras_enabled is False


def test_profile_arithmetic(sensors: sensors_spec.Sensors) -> None:
    p = sensors.lidars[0].profile
    assert p.ticks_per_rotation == 960
    assert p.firing_rate_hz == 9600
    assert p.cropped_beams == 721
    lower, upper = p.crop_bounds_rad
    assert (math.degrees(lower), math.degrees(upper)) == pytest.approx((-135.0, 135.0))


def test_crop_filter(sensors: sensors_spec.Sensors) -> None:
    for lidar in sensors.lidars:
        assert lidar.isaac_topic.startswith("/isaac/"), "Isaac-only topics live under /isaac"
        chain = sensors_spec.crop_filter_params(lidar.profile)
        crop, invalid = chain["filter1"], chain["filter2"]
        assert crop["type"] == "laser_filters/LaserScanAngularBoundsFilter"
        lower, upper = lidar.profile.crop_bounds_rad
        half_beam = math.radians(lidar.profile.resolution_deg / 2)
        # Padded by half a beam, so the beams on +/-135 deg survive the filter's float compare.
        assert crop["params"]["lower_angle"] == pytest.approx(lower - half_beam)
        assert crop["params"]["upper_angle"] == pytest.approx(upper + half_beam)
        assert invalid["type"] == "laser_filters/LaserScanRangeFilter"
        assert invalid["params"]["lower_replacement_value"] == math.inf


def test_merger_increment_matches_lidar(sensors: sensors_spec.Sensors, pkg_src: Path) -> None:
    import importlib.util

    path = pkg_src / "launch" / "robot.launch.py"
    module_spec = importlib.util.spec_from_file_location("robot_launch", path)
    module = importlib.util.module_from_spec(module_spec)
    module_spec.loader.exec_module(module)
    merger = module.LASER_MERGER_PARAMS
    p = sensors.lidars[0].profile
    assert merger["angle_increment"] == pytest.approx(math.radians(p.resolution_deg), abs=1e-9)
    assert merger["range_min"] == p.range_min_m
    assert merger["range_max"] == p.range_max_m
    assert merger["scan_time"] == pytest.approx(1.0 / p.rate_hz)
    assert {merger["laser_1_topic"], merger["laser_2_topic"]} == {
        lidar.topic for lidar in sensors.lidars
    }


def test_omni_lidar_attributes(sensors: sensors_spec.Sensors) -> None:
    attrs = sensors_spec.omni_lidar_attributes(sensors.lidars[0].profile)
    core = "omni:sensor:Core:"
    # A full turn: partial windows publish nothing on Isaac 6.2.0 (ADR-0002).
    start, end = attrs[core + "validStartAzimuthDeg"], attrs[core + "validEndAzimuthDeg"]
    assert (start, end) == (0.0, 360.0)
    # A whole scan per tick: tick rate equals scan rate.
    assert attrs["omni:sensor:tickRate"] == float(attrs[core + "scanRateBaseHz"])
    assert attrs[core + "patternFiringRateHz"] == 9600
    assert attrs[core + "accumulateOutputs"] is True
    assert attrs[core + "maxReturns"] == 1
    assert attrs[core + "numberOfEmitters"] == attrs[core + "numberOfChannels"] == 1
    emitter = [k for k in attrs if k.startswith(core + "emitterState:s001:")]
    assert {len(attrs[k]) for k in emitter} == {1}, "one emitter: every per-emitter array has 1"


@pytest.mark.parametrize(
    ("mutate", "message"),
    [
        (lambda d: d["lidar_profile"].update(resolution_deg=0.37), "whole number"),
        (lambda d: d["lidar_profile"].update(fov_deg=361.0), "<= 360"),
        (lambda d: d["lidar_profile"].update(range_min_m=30.0), "range_min_m must be <"),
        (lambda d: d["lidar_profile"].update(rate_hz=10.5), "integer"),
        (lambda d: d["lidar_profile"].update(range_noise_m=-0.1), ">= 0"),
        (lambda d: d["lidar_profile"].pop("resolution_deg"), "keys must be"),
        (lambda d: d["lidars"][1].update(topic="/scan_left"), "duplicate topic"),
        (lambda d: d["lidars"][1].update(isaac_topic="/scan_left"), "used twice"),
        (lambda d: d["lidars"][0].update(topic="scan_left"), "absolute topic"),
        (lambda d: d["lidars"].clear(), "non-empty list"),
        (lambda d: d["imu"].update(rate=200), "keys must be"),
        (lambda d: d["cameras"].update(enabled="yes"), "true or false"),
    ],
)
def test_malformed_is_rejected(raw: dict, mutate, message: str) -> None:
    data = copy.deepcopy(raw)
    mutate(data)
    with pytest.raises(sensors_spec.SensorsError, match=message):
        sensors_spec.parse(data)


def test_unknown_link_is_rejected(sensors: sensors_spec.Sensors) -> None:
    with pytest.raises(sensors_spec.SensorsError, match="imu_link"):
        sensors_spec.check_links(sensors, {"lidar_l_link", "lidar_r_link"})
