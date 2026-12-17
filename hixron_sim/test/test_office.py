"""The generated files of the simulation, and the scenario."""

import math
from pathlib import Path
from xml.etree import ElementTree as ET

import yaml

from hixron_sim import make_tiago, make_world

PACKAGE = Path(__file__).resolve().parents[1]
ONTOLOGY = PACKAGE.parent / "hixron" / "data" / "office" / "ontology.csv"
SCENARIO = yaml.safe_load((PACKAGE / "config" / "office.yaml").read_text())


def models() -> dict[str, list[float]]:
    world = ET.parse(PACKAGE / "worlds" / "office.sdf").getroot().find("world")
    assert world.get("name") == "office"
    return {m.get("name"): [float(v) for v in m.find("pose").text.split()]
            for m in world.findall("model") if m.find("pose") is not None}


def test_the_committed_world_is_what_the_script_writes():
    ros1 = PACKAGE / "worlds" / "ros1" / "icra_office_w_floor_and_people.world"
    assert make_world.build(ros1, ONTOLOGY, "office") == (PACKAGE / "worlds" / "office.sdf").read_text()


def test_the_committed_robot_is_what_the_script_writes():
    pal = PACKAGE / "models" / "tiago"
    assert make_tiago.build(str(pal / "tiago.urdf"), str(pal)) == (PACKAGE / "models" / "tiago_gz.urdf").read_text()


def test_the_head_turns_and_nothing_else_does():
    robot = ET.parse(PACKAGE / "models" / "tiago_gz.urdf").getroot()
    moving = {j.get("name") for j in robot.findall("joint") if j.get("type") != "fixed"}
    assert make_tiago.HEAD_JOINT in moving
    assert not [j for j in moving if j.startswith(("arm_", "torso_", "head_2"))]


def test_every_object_and_person_of_the_ontology_is_in_the_world():
    names = [row.split(",")[1] for row in ONTOLOGY.read_text().splitlines()[1:]]
    assert {n for n in names if not n.startswith("wall")} | {"walls"} <= set(models())


def test_what_moves_exists_and_really_moves():
    placed = models()
    for event in SCENARIO["events"]:
        for name, to in event.get("move", {}).items():
            assert math.hypot(to["x"] - placed[name][0], to["y"] - placed[name][1]) > 0.2
        assert set(event.get("leave", {})) - {"after"} <= set(event.get("move", {}))
        assert event.get("signal", {}).get("person", "human_1") in placed


def test_the_navigation_uses_the_behaviour_tree_of_this_package():
    text = (PACKAGE / "config" / "nav2.yaml").read_text()
    assert "hixron_sim)/behavior_trees/wait_and_try_again.xml" in text
    ET.parse(PACKAGE / "behavior_trees" / "wait_and_try_again.xml")
