# hixron-hfr2023

HiXRoN (Hierarchical eXplainable Robot Navigation) is a framework for explaining the navigation of a robot. It decides on four levels, one after the other: what to explain, when, how, and for how long.

This is the code for

> Amar Halilovic and Senka Krivic (2024). Towards a Holistic Framework for Explainable Robot Navigation. Human-Friendly Robotics 2023 (HFR 2023), Springer, pp. 213-228. [doi:10.1007/978-3-031-55000-3_15](https://doi.org/10.1007/978-3-031-55000-3_15)

The publication describes the framework and leaves its implementation to future work. I wrote this implementation afterwards. It has all four levels with every strategy that the publication names, and runs with ROS 2, Nav2, Gazebo and a simulated TIAGo robot. I use it with ROS 2 Lyrical on Ubuntu 26.04.

## The four levels

| Level | Choices |
|---|---|
| 1. What | a planning failure, a deviation from the route, or why a route or a motion is the best one, each for the global or the local planner |
| 2. When | at every time step, when a human is detected, when a human is in need of an explanation, or when a human asks |
| 3. How | visual, textual, verbal, expressive, or any combination of them |
| 4. How long | until the action is finished, until the need is fulfilled, or until the dialogue has ended |

Each level chooses from the situation. Levels 2 to 4 can also be set to one strategy.

## Installation

With ROS 2 Lyrical installed and `rosdep` set up (`sudo rosdep init && rosdep update`, once per computer):

```bash
source /opt/ros/lyrical/setup.bash
mkdir -p ~/hixron_ws/src && cd ~/hixron_ws/src
git clone https://github.com/ah96/hixron-hfr2023.git
cd ..
rosdep install --from-paths src --ignore-src -y
colcon build
source install/setup.bash
```

`rosdep` installs Nav2 and Gazebo as well. The robot speaks with `spd-say`, which is part of Ubuntu Desktop (package `speech-dispatcher`). Another command can be set with `speech_command`.

## Running

```bash
ros2 launch hixron_sim office.launch.py
```

Gazebo and RViz open. The robot drives to the coffee machine. A person asks about its way, a chair and two people block it, and another person needs an explanation, so that the robot interrupts its way for them. The launch ends when the robot has reached its goal and has explained its route, after about one and a half minutes.

| Command | What it does |
|---|---|
| `ros2 launch hixron_sim office.launch.py timing:=human_asks` | one strategy for level 2: `every_step`, `human_detected`, `human_in_need`, `human_asks` or `auto` |
| `ros2 launch hixron_sim office.launch.py representation:=verbal+expressive` | one combination for level 3, of `visual`, `textual`, `verbal` and `expressive`, or `auto` |
| `ros2 launch hixron_sim office.launch.py duration:=action_finished` | one strategy for level 4: `action_finished`, `need_fulfilled`, `dialogue_ended` or `auto` |
| `ros2 run hixron interface` | a dialogue with the robot in a second terminal, until Ctrl-D |
| `ros2 run hixron interface "Why did you choose this motion?"` | a single question |
| any launch with `gui:=false rviz:=false` | a run without windows |
| `ros2 launch hixron hixron.launch.py` | the framework alone, for a robot that already uses Nav2 with the local planner DWB |
| `colcon test && colcon test-result --verbose` | the tests |

All commands run in the workspace folder, after `source install/setup.bash`.

## What is here

```
hixron/        ROS 2 package of the framework: the four levels, the node, the interface in the terminal, tests
hixron_sim/    ROS 2 package of the office: world, TIAGo, map, Nav2 parameters, and people who block, signal and ask
TUTORIAL.md    the framework level by level, the node, the simulation, and how the publication was put into code
```

## Related

[explanation-representation-tahri2024](https://github.com/ah96/explanation-representation-tahri2024), [explanation-planning-icra2024](https://github.com/ah96/explanation-planning-icra2024) and [personality-explanations-icsr2023](https://github.com/ah96/personality-explanations-icsr2023) study single levels of the framework with people. [explainable_navigation](https://github.com/ah96/explainable_navigation) holds my explanation methods for ROS 2.

## License

MIT, see [LICENSE](LICENSE). Two parts come from others under the Apache License 2.0: the description of the TIAGo in `hixron_sim/models/tiago/` by PAL Robotics, with its licences in the folder, and the default Nav2 parameters that `hixron_sim/config/nav2.yaml` is based on.
