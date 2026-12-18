#    Copyright 2026 ROS-Industrial
#
#    Licensed under the Apache License, Version 2.0 (the "License");
#    you may not use this file except in compliance with the License.
#    You may obtain a copy of the License at
#
#        http://www.apache.org/licenses/LICENSE-2.0
#
#    Unless required by applicable law or agreed to in writing, software
#    distributed under the License is distributed on an "AS IS" BASIS,
#    WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
#    See the License for the specific language governing permissions and
#    limitations under the License.

import importlib.util
import os
import sys

import yaml
import pytest

BUS = """
master: {node_id: 1, driver: "ros2_canopen::MasterDriver", package: "canopen_master_driver"}
defaults:
  dcf: "drive_a.eds"
  period: 10
  driver: "ros2_canopen::Cia402Driver"
  package: "canopen_402_driver"
  tpdo: {1: {enabled: true}, 2: {enabled: true}}
nodes:
  axis_1: {node_id: 2}
  gripper:
    node_id: 3
    dcf: "gripper.eds"
    period: 20
    driver: "ros2_canopen::ProxyDriver"
    package: "canopen_proxy_driver"
    tpdo: {1: {enabled: false}}
"""


MASTER = 'master: {node_id: 1, driver: "ros2_canopen::MasterDriver", package: "p"}\n'


def run_cogen(tmp_path, monkeypatch, bus):
    path = os.path.join(os.path.dirname(__file__), "..", "cogen", "cogen.py")
    spec = importlib.util.spec_from_file_location("cogen_under_test", path)
    cogen = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(cogen)

    inp, out = tmp_path / "bus.yml", tmp_path / "out.yml"
    inp.write_text(bus)
    argv = ["cogen", "--input-file", str(inp), "--output-file", str(out)]
    monkeypatch.setattr(sys, "argv", argv)
    cogen.main()
    return yaml.safe_load(out.read_text())


@pytest.mark.parametrize(
    "bus, reason",
    [
        # flat layout without `nodes` (upstream issue #330)
        (MASTER + "joint_1: {node_id: 2}\n", "no 'nodes' entry"),
        ("nodes: {joint_1: {node_id: 2}}\n", "no 'master' entry"),
        # `nodes` written as a list (upstream issue #232)
        (MASTER + "nodes:\n  - joint_1: {node_id: 2}\n", "'nodes' must be a mapping"),
        (MASTER + "nodes: {joint_1: [2]}\n", "node 'joint_1' must be a mapping"),
        (MASTER + "nodes:\n", "'nodes' is empty"),
        (MASTER + "nodes: {}\n", "'nodes' is empty"),
        (MASTER + "nodes: {master: {node_id: 2}}\n", "cannot be called 'master'"),
        ("master:\nnodes: {joint_1: {node_id: 2}}\n", "'master' must be a mapping"),
        (MASTER + "options: [dcf_path]\nnodes: {joint_1: {node_id: 2}}\n", "'options' must be"),
        # an empty bus.yml
        ("", "must be a mapping with"),
        (MASTER + "defaults: [period]\nnodes: {joint_1: {node_id: 2}}\n", "'defaults' must be"),
    ],
)
def test_bad_bus_config_fails(tmp_path, monkeypatch, capsys, bus, reason):
    with pytest.raises(SystemExit) as exit_info:
        run_cogen(tmp_path, monkeypatch, bus)
    assert exit_info.value.code not in (0, None)
    message = str(exit_info.value.code) + capsys.readouterr().err
    assert str(tmp_path / "bus.yml") in message
    assert reason in message
    assert not (tmp_path / "out.yml").exists()


def test_empty_defaults_and_options_sections(tmp_path, monkeypatch):
    # a section with every line commented out is None
    bus = MASTER + "options:\ndefaults:\nnodes: {joint_1: {node_id: 2}}\n"
    res = run_cogen(tmp_path, monkeypatch, bus)
    assert res["joint_1"] == {"node_id": 2}
    assert res["options"] == {}


def test_node_entries_override_defaults(tmp_path, monkeypatch):
    res = run_cogen(tmp_path, monkeypatch, BUS)
    gripper = res["gripper"]
    assert gripper["dcf"] == "gripper.eds"
    assert gripper["period"] == 20
    assert gripper["driver"] == "ros2_canopen::ProxyDriver"
    assert gripper["package"] == "canopen_proxy_driver"
    # a nested entry is replaced as a whole, not merged
    assert gripper["tpdo"] == {1: {"enabled": False}}
    # keys the node does not set come from the defaults
    assert res["axis_1"] == {
        "node_id": 2,
        "dcf": "drive_a.eds",
        "period": 10,
        "driver": "ros2_canopen::Cia402Driver",
        "package": "canopen_402_driver",
        "tpdo": {1: {"enabled": True}, 2: {"enabled": True}},
    }


def test_empty_node_gets_defaults(tmp_path, monkeypatch):
    res = run_cogen(tmp_path, monkeypatch, BUS + "  axis_2:\n")
    assert res["axis_2"] == {
        "dcf": "drive_a.eds",
        "period": 10,
        "driver": "ros2_canopen::Cia402Driver",
        "package": "canopen_402_driver",
        "tpdo": {1: {"enabled": True}, 2: {"enabled": True}},
    }
