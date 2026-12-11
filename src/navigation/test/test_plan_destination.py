"""Plan destinations use autonomy cruise height across flights."""

from types import SimpleNamespace

import pytest

from test_pilot_takeover import node
from navigation.state import MissionState


@pytest.mark.parametrize("altitude", [-100.0, 10000.0])
def test_plan_ignores_altitude_and_uses_current_cruise_height(node, altitude):
    node.state = MissionState.IDLE
    node.reference = (18.0, -66.0, 10.0)
    request = SimpleNamespace(latitude=18.001, longitude=-66.002,
                              altitude=altitude, use_cruise_altitude=True, cruise_altitude_m=0.0)
    response = node._set_gps(request, SimpleNamespace())
    assert response.accepted
    assert node.destination[:2] != (0.0, 0.0)
    node.takeoff_point = (0.0, 0.0, -2.0)
    node.parameters["cruise_altitude_m"] = 7.0
    assert node._flight_z() == -9.0
    node.takeoff_point = (0.0, 0.0, 1.0)
    assert node._flight_z() == -6.0


def test_explicit_destination_restores_altitude_behavior(node):
    node.state = MissionState.IDLE
    node.reference = (18.0, -66.0, 10.0)
    node.use_cruise_altitude = True
    response = node._set_gps(SimpleNamespace(latitude=18.001, longitude=-66.002,
                                           altitude=100.0, use_cruise_altitude=False, cruise_altitude_m=0.0),
                             SimpleNamespace())
    assert response.accepted
    assert not node.use_cruise_altitude
    assert node._flight_z() == -90.0


def test_active_mission_rejects_plan_without_changing_height(node):
    node.reference = (18.0, -66.0, 10.0)
    destination = node.destination
    response = node._set_gps(SimpleNamespace(latitude=18.001, longitude=-66.002,
                                           altitude=0.0, use_cruise_altitude=True, cruise_altitude_m=0.0),
                             SimpleNamespace())
    assert not response.accepted
    assert node.destination == destination
    assert not node.use_cruise_altitude


def gps(node, height):
    return node._set_gps(SimpleNamespace(latitude=18.001, longitude=-66.002, altitude=0.0,
                                         use_cruise_altitude=True, cruise_altitude_m=height),
                         SimpleNamespace())


def test_plan_height_applies_to_one_mission_only(node):
    node.state = MissionState.IDLE
    node.reference = (18.0, -66.0, 10.0)
    node.takeoff_point = (0.0, 0.0, 0.0)
    assert gps(node, 9.0).accepted
    assert node._flight_z() == -9.0
    assert gps(node, 0.0).accepted
    assert node._flight_z() == -5.0


@pytest.mark.parametrize("height", [1.9, 15.1, -3.0, float("nan")])
def test_plan_height_outside_limits_rejected(node, height):
    node.state = MissionState.IDLE
    node.reference = (18.0, -66.0, 10.0)
    destination = node.destination
    response = gps(node, height)
    assert not response.accepted
    assert "2 to 15 m" in response.message
    assert node.destination == destination
