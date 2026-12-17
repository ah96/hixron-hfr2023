"""Builds the Gazebo world of the simulation from the ROS 1 world and the ontology.

    python3 -m hixron_sim.make_world \\
        --ros1 worlds/ros1/icra_office_w_floor_and_people.world \\
        --ontology ../hixron/data/office/ontology.csv \\
        --name office --out worlds/office.sdf

The experiments ran in Gazebo Classic, whose worlds the current Gazebo cannot
load as they are. Two kinds of models are in them:

* Walls, tables and bookshelves consist of plain boxes and cylinders. They are
  copied with their poses.
* Chairs, people and most of the office furniture are meshes of other authors,
  which are not part of this repository. Each is replaced by a simple shape of
  the same kind, at the place and with the size that the ontology gives.

The origin of a replaced model is the centre of its box, so that the pose of the
model in Gazebo is the position of the object in the ontology. All models are
static. A scenario moves them through the ``set_pose`` service of the world.

The lowest compartment of each bookshelf is filled with books. The laser of the
robot is 0.09 m above the floor and would otherwise look into the empty shelf,
while the map of the navigation shows a closed box.
"""

from __future__ import annotations

import argparse
import csv
import math
import re
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

WOOD, DARK_WOOD, GREY, DARK, WHITE = "0.72 0.53 0.34", "0.45 0.30 0.18", "0.6 0.6 0.6", "0.15 0.15 0.17", "0.93 0.93 0.93"
FABRIC, GREEN, SKIN, BOOKS = "0.35 0.42 0.55", "0.20 0.50 0.22", "0.87 0.69 0.56", "0.50 0.20 0.18"
SHIRTS = ("0.70 0.25 0.25", "0.25 0.40 0.70", "0.30 0.55 0.35", "0.75 0.60 0.25", "0.50 0.35 0.60", "0.35 0.60 0.65")
#: colour of a copied model, by the start of its name
COPIED_COLOURS = {"wall": "0.85 0.85 0.82", "bookshelf": DARK_WOOD, "table": WOOD, "floor": "0.70 0.66 0.60",
                  "coffee_box": "0.55 0.15 0.12"}
#: heading of an object, by the column ``orientation`` of the ontology
YAW = {"r": 0.0, "t": math.pi / 2, "l": math.pi, "b": -math.pi / 2}
#: models whose name in the ROS 1 world is not the one in the ontology
RENAMED = {"table_2": "table_3", "table_3": "table_2"}
#: things on a desk, drawn at the poses of the ROS 1 world
DESK_ITEMS = ("monitor", "laptop", "cup")

_HEADER = """<?xml version="1.0"?>
<!-- Written by make_world.py. Change the script and run it again instead of editing this file. -->
<sdf version="1.10">
  <world name="{name}">
    <physics name="default_physics" type="ignored">
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <scene><ambient>0.6 0.6 0.6 1</ambient><background>0.8 0.85 0.9 1</background><shadows>false</shadows></scene>
    <light type="directional" name="sun">
      <pose>0 0 10 0 0 0</pose><cast_shadows>false</cast_shadows>
      <diffuse>0.8 0.8 0.8 1</diffuse><specular>0.2 0.2 0.2 1</specular><direction>-0.5 0.1 -0.9</direction>
    </light>
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision"><geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry></collision>
        <visual name="visual"><geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
          <material><ambient>0.5 0.5 0.5 1</ambient><diffuse>0.5 0.5 0.5 1</diffuse></material></visual>
      </link>
    </model>
"""


@dataclass(frozen=True)
class Shape:
    """A box, cylinder or sphere with its pose in the model and its colour."""

    #: ``"box"`` (x, y, z), ``"cylinder"`` (radius, length) or ``"sphere"`` (radius)
    kind: str
    size: tuple[float, ...]
    pose: tuple[float, ...]
    colour: str
    #: without a collision the robot can neither see nor hit it
    collision: bool = True

    def sdf(self, n: int) -> str:
        if self.kind == "box":
            inner = f"<size>{_numbers(self.size)}</size>"
        else:
            inner = f"<radius>{self.size[0]:g}</radius>"
            if self.kind == "cylinder":
                inner += f"<length>{self.size[1]:g}</length>"
        geometry = f"<geometry><{self.kind}>{inner}</{self.kind}></geometry>"
        pose = f"<pose>{_numbers(self.pose)}</pose>"
        out = (f'        <visual name="visual_{n}">{pose}{geometry}<material><ambient>{self.colour} 1</ambient>'
               f"<diffuse>{self.colour} 1</diffuse></material></visual>\n")
        if self.collision:
            out += f'        <collision name="collision_{n}">{pose}{geometry}</collision>\n'
        return out


def _numbers(values) -> str:
    return " ".join(f"{round(v, 5):g}" for v in values)


def _box(x, y, z, sx, sy, sz, colour, collision=True) -> Shape:
    """A box whose lower side is at height ``z``."""
    return Shape("box", (sx, sy, sz), (x, y, z + sz / 2, 0, 0, 0), colour, collision)


def _cylinder(x, y, z, radius, length, colour, collision=True) -> Shape:
    """A cylinder whose lower side is at height ``z``."""
    return Shape("cylinder", (radius, length), (x, y, z + length / 2, 0, 0, 0), colour, collision)


def _legs(dx, dy, height, colour) -> list[Shape]:
    return [_cylinder(sx * (dx / 2 - 0.03), sy * (dy / 2 - 0.03), 0, 0.02, height, colour)
            for sx in (-1, 1) for sy in (-1, 1)]


def chair(dx: float, dy: float) -> list[Shape]:
    """A chair that faces along x. It is closed below the seat.

    Thin legs appear and disappear in the costmap, since a beam that passes next to a leg
    clears its cell. The robot would then change its route all the time.
    """
    return [_box(0, 0, 0, dx, dy, 0.48, WOOD), _box(-dx / 2 + 0.02, 0, 0.48, 0.04, dy, 0.42, WOOD)]


def office_chair(dx: float, dy: float) -> list[Shape]:
    return [_cylinder(0, 0, 0.03, 0.45 * dx, 0.1, DARK), _cylinder(0, 0, 0.13, 0.03, 0.3, GREY),
            _box(0, 0, 0.43, dx, dy, 0.07, DARK), _box(-dx / 2 + 0.03, 0, 0.5, 0.05, dy, 0.5, DARK)]


def table(dx: float, dy: float) -> list[Shape]:
    return [*_legs(dx, dy, 0.71, GREY), _box(0, 0, 0.71, dx, dy, 0.04, WOOD)]


def desk(dx: float, dy: float) -> list[Shape]:
    """A desk with a closed side below each end of its longer side."""
    along_x = dx > dy
    sides = [(s * (dx / 2 - 0.1), 0, 0.2, dy) if along_x else (0, s * (dy / 2 - 0.1), dx, 0.2) for s in (-1, 1)]
    return [_box(0, 0, 0.71, dx, dy, 0.04, WOOD), *(_box(x, y, 0, sx, sy, 0.71, WOOD) for x, y, sx, sy in sides)]


def sofa(dx: float, dy: float) -> list[Shape]:
    return [_box(0, 0, 0.02, dx, dy, 0.4, FABRIC),
            *(_box(s * (dx / 2 - 0.08), 0, 0.42, 0.16, dy, 0.18, FABRIC) if dx > dy
              else _box(0, s * (dy / 2 - 0.08), 0.42, dx, 0.16, 0.18, FABRIC) for s in (-1, 1))]


def trash_bin(dx: float, dy: float) -> list[Shape]:
    return [_cylinder(0, 0, 0, dx / 2, 0.35, DARK)]


def plant(dx: float, dy: float) -> list[Shape]:
    return [_cylinder(0, 0, 0, dx / 2, 0.5, WHITE),
            Shape("sphere", (0.3,), (0, 0, 0.85, 0, 0, 0), GREEN, False)]


def coffee_machine(dx: float, dy: float) -> list[Shape]:
    return [_box(0, 0, 1.02, dx, dy, 0.38, DARK)]


def door(dx: float, dy: float) -> list[Shape]:
    return [_box(0, 0, 0, dx, dy + 0.02, 2.0, DARK_WOOD)]


def human(shirt: str) -> list[Shape]:
    """A standing person. The laser of the robot sees the two legs."""
    return [*(_cylinder(0, s * 0.1, 0, 0.07, 0.85, DARK) for s in (-1, 1)),
            _cylinder(0, 0, 0.85, 0.17, 0.6, shirt),
            *(_cylinder(0, s * 0.22, 0.85, 0.045, 0.58, shirt) for s in (-1, 1)),
            Shape("sphere", (0.12,), (0, 0, 1.6, 0, 0, 0), SKIN)]


def desk_item(kind: str) -> list[Shape]:
    if kind == "monitor":
        return [_box(0, 0, 0, 0.2, 0.15, 0.02, DARK, False), _box(0, 0, 0.1, 0.5, 0.04, 0.32, DARK, False)]
    if kind == "laptop":
        return [_box(0, 0, 0, 0.33, 0.23, 0.02, GREY, False), _box(0, 0.11, 0.02, 0.33, 0.02, 0.21, DARK, False)]
    return [_cylinder(0, 0, 0, 0.035, 0.09, GREEN, False)]


#: shape of a replaced model, by its name without the number
FURNITURE = {"table": table, "desk": desk, "sofa": sofa, "trash_bin": trash_bin, "vase": plant,
             "coffee_machine": coffee_machine, "door": door}


def model(name: str, pose, shapes: list[Shape]) -> str:
    return (f'    <model name="{name}">\n      <static>true</static>\n      <pose>{_numbers(pose)}</pose>\n'
            f'      <link name="link">\n' + "".join(s.sdf(n) for n, s in enumerate(shapes))
            + "      </link>\n    </model>\n")


def _pose(element: ET.Element | None) -> tuple[float, ...]:
    return tuple(float(v) for v in element.text.split()) if element is not None else (0.0,) * 6


def _compose(a: tuple[float, ...], b: tuple[float, ...]) -> tuple[float, ...]:
    """Pose ``b`` given in the frame ``a``. The copied models only turn about the vertical axis."""
    c, s = math.cos(a[5]), math.sin(a[5])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2], b[3], b[4], a[5] + b[5])


def _in_frame(a: tuple[float, ...], b: tuple[float, ...]) -> tuple[float, ...]:
    """World pose ``b`` seen from the frame ``a``, the reverse of ``_compose``."""
    c, s = math.cos(a[5]), math.sin(a[5])
    x, y = b[0] - a[0], b[1] - a[1]
    return (c * x + s * y, -s * x + c * y, b[2] - a[2], b[3], b[4], b[5] - a[5])


def copied_shapes(element: ET.Element, state: ET.Element | None) -> list[Shape] | None:
    """The shapes of a ROS 1 model, or ``None`` if it has a mesh.

    The saved state of the world holds the pose of each link in the world. It counts, not the
    pose in the definition of the model.
    """
    if element.find(".//mesh") is not None:
        return None
    name = element.get("name")
    colour = next((c for start, c in COPIED_COLOURS.items() if name.startswith(start)), GREY)
    shapes = []
    for link in element.findall("link"):
        saved = state.find(f"link[@name='{link.get('name')}']/pose") if state is not None else None
        link_pose = _in_frame(_pose(state.find("pose")), _pose(saved)) if saved is not None else _pose(link.find("pose"))
        for visual in link.findall("visual"):
            geometry = visual.find("geometry")[0]
            if geometry.tag == "box":
                size = tuple(float(v) for v in geometry.find("size").text.split())
            elif geometry.tag == "cylinder":
                size = (float(geometry.find("radius").text), float(geometry.find("length").text))
            else:
                return None
            shapes.append(Shape(geometry.tag, size, _compose(link_pose, _pose(visual.find("pose"))), colour,
                                collision=name != "floor"))
    if name.startswith("bookshelf"):
        width = max(s.size[0] for s in shapes)
        shapes.append(_box(0, -0.195, 0.06, width - 0.04, 0.39, 0.3, BOOKS))
    return shapes


def build(ros1: Path, ontology: Path, name: str) -> str:
    world = ET.parse(ros1).getroot().find("world")
    state = {m.get("name"): m for m in world.find("state").findall("model")}
    with open(ontology, newline="") as fh:
        rows = {r["gazebo_label"]: r for r in csv.DictReader(fh)}
    models, n_human = [], 0
    for element in world.findall("model"):
        label = element.get("name")
        if label == "ground_plane":
            continue
        saved = state.get(label)
        pose = _pose((saved if saved is not None else element).find("pose"))
        label = RENAMED.get(label, label)
        shapes = copied_shapes(element, saved)
        kind = re.sub(r"_\d.*$", "", label)
        if shapes is not None:
            models.append(model(label, pose, shapes))
        elif label.startswith(("citizen", "human")):
            n_human += 1
            label = f"human_{n_human}" if label.startswith("citizen") else label
            x, y = ((float(rows[label]["c_map_x"]), float(rows[label]["c_map_y"])) if label in rows else pose[:2])
            shirt = SHIRTS[(int(label.split("_")[1]) - 1) % len(SHIRTS)]
            models.append(model(label, (x, y, 0, 0, 0, pose[5]), human(shirt)))
        elif kind in DESK_ITEMS or label.startswith(DESK_ITEMS):
            item = next(i for i in DESK_ITEMS if label.startswith(i))
            models.append(model(label, (pose[0], pose[1], pose[2], 0, 0, pose[5]), desk_item(item)))
        elif label in rows:
            row = rows[label]
            dx, dy = float(row["d_map_x"]), float(row["d_map_y"])
            x, y, yaw = float(row["c_map_x"]), float(row["c_map_y"]), 0.0
            if kind == "chair":
                yaw = YAW[row["orientation"]]
                shapes = (office_chair if element.find(".//*[uri='model://office_chair/meshes/chair_base.dae']")
                          is not None else chair)(dx, dy)
            else:
                shapes = FURNITURE[kind](dx, dy)
            models.append(model(label, (x, y, 0, 0, 0, yaw), shapes))
    return _HEADER.format(name=name) + "".join(models) + "  </world>\n</sdf>\n"


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--ros1", type=Path, required=True, help="the Gazebo Classic world")
    p.add_argument("--ontology", type=Path, required=True)
    p.add_argument("--name", required=True, help="name of the new world")
    p.add_argument("--out", type=Path, required=True)
    args = p.parse_args()
    args.out.write_text(build(args.ros1, args.ontology, args.name))
    print(f"written to {args.out}")


if __name__ == "__main__":
    main()
