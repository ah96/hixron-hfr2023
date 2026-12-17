# hixron-hfr2023: tutorial

For a reader who is new to the topic. Each section on code names its file. Files without a folder are in `hixron/hixron/`.

## Contents

1. A run through the office
2. The framework step by step
3. Level 1: what to explain
4. Level 2: when to explain
5. Level 3: how to explain
6. Level 4: how long to explain
7. The dialogue
8. The node
9. The simulation
10. From the publication to the code
11. Another room or another robot
12. A tour of the code
13. Open work

## 1. A run through the office

With all levels set to `auto`, this is what happens:

| Event | What | When and for whom | How | How long |
|---|---|---|---|---|
| the robot starts, a person stands nearby | it follows its route | human detected | textual, verbal | until the action is finished |
| they ask "Why do you take this way?" | global optimality | human asks | all four | until the dialogue has ended |
| a chair blocks the way past the desks | global deviation | human detected | all four | until the action is finished |
| two people block the other way | global failure | human detected | all four | until the action is finished |
| a person looks at the robot and gestures | the deviation it is still making | human in need | all four | until the need is fulfilled |
| the robot arrives | global optimality, of the whole route | human detected | all four | until the action is finished |

Its words are, among others:

> I take the way past desk_2, bookshelf_1 and desk_1, because it is 3.6 metres shorter than the way past bookshelf_1 and table_3.

> I have changed my route, because chair_2 is in the way.

> I have stopped, because I find no route to the coffee machine. human_5 and human_4 are in my way. human_5 and human_4, could you please move?

> I can only explain a part of it, since I have stopped in the middle of it. I have changed my route, because chair_2 is in the way. Does this answer your question?

> I took this way. The way past desk_2, bookshelf_1 and desk_1 would have been shorter, but chair_2 blocked it.

## 2. The framework step by step

`framework.py` goes through the seven steps of the publication at every time step:

1. **Input.** The state of the robot and its navigation, the ontology of the room, and the state of the people. `context.py` holds them, `node.py` gathers them.
2. **Target and scope.** Together they are the core explanation, without a form for people yet.
3. **Timing.** The moment, and the person who receives the explanation.
4. **Representation.**
5. **Duration.**
6. **Interface.** The explanation is drawn, written, spoken or expressed.
7. **Iteration.** The person can ask again, and set the levels with their question.

A new explanation replaces the current one if it is about a failure or a deviation that was not explained before, or if a person is in need. While the robot attends to a person, nothing else interrupts it.

## 3. Level 1: what to explain

`target.py` keeps what the planners report and chooses the target. A failure goes first, then a deviation. The whole route is explained when it is completed.

| Target | Global | Local |
|---|---|---|
| failure | the global planner finds no route | the local planner finds no motion along the route |
| deviation | a new route differs from the one before | the local plan leaves the route |
| optimality | the route against another route | the motion against another motion |

- **Causes.** `world.py` finds what was moved into the route that the robot left or cannot follow. Each move is the cause of one event only. A robot that plans another route for no such reason does not explain it.
- **Two routes differ** if their middle points are more than 1 m apart (`deviation.py`). The local plan leaves the route if it is more than 0.3 m away from it for 0.6 s.
- **Global optimality** (`alternatives.py`). Nav2 returns only the best route. The other ones are planned here, on a grid of the ontology. If the shortest route through the room without movable objects and people is blocked, the explanation names what blocks it. Otherwise the route is compared with the best one that takes another way.
- **Local optimality** (`alternatives.py`). The local planner DWB rates several hundred motions at each step and publishes all ratings. The chosen motion is compared with driving straight ahead, since this is what a person expects. The explanation names the criterion in which the two differ most. If the robot does drive straight ahead, the other motion is the best one that turns.
- If the robot follows its route, the explanation is trivial: it says just that.

## 4. Level 2: when to explain

`timing.py` finds the moment and the recipient.

| Strategy | An explanation is given |
|---|---|
| `every_step` | all the time, for nobody in particular |
| `human_detected` | to a person in the social zone of the robot, once for each event |
| `human_in_need` | to a person in the social zone who signals a need |
| `human_asks` | to the nearest person when a question comes |
| `auto` | by the last three, where a question goes first, then a need, then a detected person |

The social zone reaches up to 3.6 m, after Hall's theory of social space. A person who is further away may not be interested and can hardly hear or see the robot.

**A need** takes two different signals within 6 s (`need.py`), since a person who only looks at the robot may just be curious. The signals are the gaze, a gesture and an uncertain tone. The gaze follows from the direction in which a person faces. Gestures and tones come from a detector, on the topic `/human_signals`.

## 5. Level 3: how to explain

| Representation | What the robot does |
|---|---|
| `visual` | a layer on the map: the objects around the robot coloured by their distance, the cause in red, the route in turquoise, the route it left in grey, the route or motion it did not choose in orange |
| `textual` | words next to the robot and on a topic (`text.py`) |
| `verbal` | the same words, spoken (`speech.py`) |
| `expressive` | the head turns to the person and to the cause in turn. A light signal around the robot is red for a failure, yellow for a deviation and green otherwise |

`auto` chooses with `representation.py`. A person in the social zone gets all four. Without a person, the explanation is a picture with words, for whoever looks at a screen. That the robot follows its route needs no more than words. A wish of the person, such as "Can you show me?", goes before everything else.

## 6. Level 4: how long to explain

| Strategy | The explanation ends |
|---|---|
| `action_finished` | when the failure is solved, or the cause of the deviation is passed |
| `need_fulfilled` | when the person in need is satisfied |
| `dialogue_ended` | when the person ends the dialogue |
| `auto` | by the second one for a person in need, by the third one after a question, and by the first one otherwise |

- Every explanation stays for at least 4 s, so that it can be read or heard (`duration.py`).
- For a person in need the robot interrupts its way (`pausing.py`). It takes back its goal, drives to the edge of their personal zone (1.2 m), explains, asks "Does this answer your question?" and drives on when they are satisfied. If it had not finished what it explains, it says that the explanation is only a part.
- With `need_fulfilled` the robot interrupts its way for every explanation that is meant for somebody, and not only for a person in need. With `action_finished` it never does.
- A dialogue and an explanation for a person in need also end when the person leaves the social zone or says nothing for 12 s.

## 7. The dialogue

`ros2 run hixron interface` takes questions in a terminal. `dialogue.py` recognises them by key words:

| A question can set | Examples |
|---|---|
| the target | "Why did you stop?" (failure), "Why did you change your route?" (deviation), "Why do you take this way?" (optimality), "Where are you going?" |
| the scope | "Why did you choose this motion?" (local), "Why this route?" (global) |
| the representation | "Can you show me?", "Please tell me", "Can you write it down?", "Can you point at it?" |
| more detail | "Can you explain that in more detail?" |

What a question leaves open follows from the explanation before it, or from the situation. "I see" or "Thank you" ends the dialogue. After "No" the robot explains the same in more detail.

## 8. The node

| Topic | Type | What it is |
|---|---|---|
| in: `/plan` | `nav_msgs/Path` | the route of the global planner |
| in: `/local_plan` | `nav_msgs/Path` | the motion that DWB has chosen |
| in: `/evaluation` | `dwb_msgs/LocalPlanEvaluation` | all motions that DWB has compared, with their ratings |
| in: `/navigate_to_pose`, `/compute_path_to_pose`, `/follow_path`, each with `/_action/status` | `action_msgs/GoalStatusArray` | whether the goal is reached, and whether a planner has failed |
| in: `/model_poses` | `tf2_msgs/TFMessage` | the poses of the movable objects and of the people, with their names |
| in: `/human_signals` | `diagnostic_msgs/KeyValue` | the name of a person, and `gesture` or `tone` |
| in: `/questions` | `std_msgs/String` | what a person says |
| out: `/explanation` | `std_msgs/String` | the choices on all four levels as JSON, when an explanation begins and ends |
| out: `/textual_explanation`, `/speech` | `std_msgs/String` | the written and the spoken words |
| out: `/head_pan` | `std_msgs/Float64` | the angle of the head |
| out: `/light_signal` | `visualization_msgs/MarkerArray` | the light signal |
| out: `/explanation_layer`, `/path_markers`, `/goal_marker`, `/movement_arrows`, `/human_markers` | `PointCloud2`, `MarkerArray` | the picture |
| out: `/textual_explanation_marker`, `/semantic_map`, `/semantic_labels` | `PointCloud2`, `MarkerArray` | the words next to the robot, and the ontology, for RViz |

| Parameter | Default | What it sets |
|---|---|---|
| `timing`, `representation`, `duration` | `auto` | the strategies of levels 2 to 4 |
| `goal_name` | my goal | what the robot calls its goal |
| `speech_command` | `spd-say` | a command that speaks the text it is given |
| `ontology`, `map_info` | the office | the objects of the room, and the size of the semantic map |
| `world_origin` | 9.0, -9.0 | where the origin of the ontology lies in the map |
| `robot_frame` | `base_footprint` | the frame of the robot |
| `tick_period` | 0.35 | seconds between two steps of the framework |

To see the choices of a run:

```bash
ros2 topic echo /explanation
```

## 9. The simulation

`office.launch.py` in `hixron_sim` starts Gazebo, the TIAGo, Nav2, the framework, RViz and the node `scenario`. `scenario.py` sends the goal and plays the people. `config/office.yaml` holds the events: where the robot has to be, and what then happens.

- **The local planner** is DWB, since it publishes all motions it has compared. A rotation shim turns the robot towards its route first, and to its final direction at the goal.
- **The behaviour tree** `behavior_trees/wait_and_try_again.xml` lets the robot stand and try again every second when it finds no route. The default tree of Nav2 clears the costmaps in this case. The robot would forget the chair and drive back to it.
- **The head** turns on the topic `/head_pan`. The arm and the torso are fixed.

Two files are generated and must not be edited by hand. Run the scripts again after a change, in the folder `hixron_sim`:

```bash
python3 -m hixron_sim.make_world --ros1 worlds/ros1/icra_office_w_floor_and_people.world --ontology ../hixron/data/office/ontology.csv --name office --out worlds/office.sdf
python3 -m hixron_sim.make_tiago
```

The map has its origin where the robot starts. A point `(x, y)` of the ontology and of the world is `(x + 9, y - 9)` in the map.

## 10. From the publication to the code

The publication describes the levels and their strategies in words. These things it leaves open, and I decided them for this implementation:

- **The strategy `auto`** on each level, with the order given in sections 3 to 6.
- **All numbers**: the distances, the times, and that a need takes two signals.
- **The ontology of the room** is known, and the poses of objects and people come from the simulator. The publication assumes a system that detects people.
- **Gestures and tones** come on a topic. No detector is part of this repository. In the simulation the scenario sends them.
- **Whether a person needs an explanation** is decided from their signals. The publication also lets the robot ask them before it explains. Here it explains first and then asks whether this has answered their question.
- **Questions** are recognised by key words, so that every choice of the framework can be followed.
- **The light signal** is drawn in RViz, since the simulated TIAGo has no lights.

## 11. Another room or another robot

1. Write an ontology with the columns of `hixron/data/office/ontology.csv`, and a map geometry like `map_info.csv` next to it.
2. Set `world_origin_x` and `world_origin_y` to the place of its origin in your map.
3. Publish the poses of the movable objects and of the people on `/model_poses`. The names have to be those of the ontology, and the labels of people start with `human`.
4. Start Nav2 with DWB and the parameters `publish_evaluation` and `publish_local_plan` set to true. With another local planner everything works but the local optimality and, if it has no topic `/local_plan`, the local deviations.
5. Start `hixron.launch.py` with your files.

I have run this only with the simulated TIAGo.

## 12. A tour of the code

In reading order: `framework.py`, then the levels: `target.py`, `timing.py`, `representation.py`, `duration.py`. Then what they use: `context.py`, `need.py`, `dialogue.py`, `text.py`, `alternatives.py`. Then the room: `ontology.py`, `semantic_map.py`, `deviation.py`, `world.py`, `layer.py`. Then the robot: `node.py`, `messages.py`, `pausing.py`, `speech.py`, `interface.py`. In `hixron_sim`: `scenario.py`, `model_poses.py`, `make_world.py`, `make_tiago.py`.

`hixron/test/test_levels.py` shows each strategy in a few lines, without ROS.

## 13. Open work

- The framework has not been evaluated with people.
- A detector for gestures and for the tone of a voice.
- Strategies that learn from the reactions of a person.
