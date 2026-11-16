import math
import os

import pytest

from robot_conga.launch_common import (
    bag_output_dir,
    bag_topics,
    discovery_servers,
    robot_name,
    start_poses,
    static_tf_arguments,
)


def test_robot_names_default_and_custom():
    assert [robot_name("tb", 1, i) for i in range(3)] == ["tb1", "tb2", "tb3"]
    assert robot_name("robot", 0, 2) == "robot2"


def test_start_poses():
    assert start_poses("", 3, 1.0) == [(0.0, 0.0, 0.0), (-1.0, 0.0, 0.0), (-2.0, 0.0, 0.0)]
    assert start_poses("0,0,90;-1,0.5,0", 2, 1.0) == [(0.0, 0.0, pytest.approx(math.pi / 2)), (-1.0, 0.5, 0.0)]
    with pytest.raises(ValueError):
        start_poses("0,0,0", 2, 1.0)


def test_discovery_servers_keeps_positions():
    assert discovery_servers("") is None
    assert discovery_servers("  ") is None
    s = "10.42.0.83:11811;127.0.0.1:11811;"
    assert discovery_servers(f" {s} ") == s
    assert discovery_servers(";127.0.0.1:11811") == ";127.0.0.1:11811"  # ID 1 only
    for bad in ("10.42.0.83", "10.42.0.83:port", ":11811"):
        with pytest.raises(ValueError):
            discovery_servers(bad)


def test_static_tf_arguments():
    assert static_tf_arguments(-1.0, 0.0, 0.0, "tb2/odom") == [
        "--x", "-1.0", "--y", "0.0", "--yaw", "0.0", "--frame-id", "world", "--child-frame-id", "tb2/odom"]


def test_bag_output_dir_and_topics():
    out = bag_output_dir("tb2", "follower", stamp=0.0)
    assert os.path.dirname(out) == os.path.join(os.path.expanduser("~"), "conga_runs")
    assert os.path.basename(out).startswith("tb2_follower_19")  # 1970 (or 1969 west of UTC)
    assert bag_topics("tb2", "follower") == [
        "/tb2/conga/pose", "/tb2/conga/reference", "/tb1/conga/pose", "/conga/leader_state"]
    assert bag_topics("tb1", "leader") == ["/tb1/conga/pose", "/tb1/conga/reference", "/conga/leader_state"]
    assert "/virtual/conga/pose" in bag_topics("tb2", "virtual_test")
