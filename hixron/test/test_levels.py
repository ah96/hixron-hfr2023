"""The four levels of HiXRoN, one at a time and together, without ROS."""

import math
from pathlib import Path

import numpy as np
import pytest

from hixron import dialogue, duration, representation, text, timing
from hixron.alternatives import Motion, compare_motions, compare_routes
from hixron.context import Context, Person
from hixron.dialogue import understand
from hixron.framework import HiXRoN
from hixron.geometry import Pose2D
from hixron.need import GESTURE, TONE, NeedDetector
from hixron.ontology import load_ontology
from hixron.representation import EXPRESSIVE, REPRESENTATIONS, TEXTUAL, VERBAL, VISUAL
from hixron.semantic_map import load_map_info
from hixron.target import DEVIATION, FAILURE, GLOBAL, LOCAL, ON_ROUTE, OPTIMALITY, Navigation, Target
from hixron.world import World

OFFICE = Path(__file__).resolve().parents[1] / "data" / "office"
START, GOAL = (-9.0, 9.0), (-8.4, 2.4)


def line(*points, step=0.05):
    parts = [np.linspace(a, b, max(1, round(math.dist(a, b) / step)), endpoint=False)
             for a, b in zip(points, points[1:])]
    return np.vstack([*parts, [points[-1]]])


LEFT = line(START, (-8.5, 8.0), (-8.5, 4.2), GOAL)
MIDDLE = line(START, (-6.5, 8.5), (-6.5, 3.5), (-7.8, 2.6), GOAL)


@pytest.fixture
def world():
    return World(load_ontology(OFFICE / "ontology.csv"), load_map_info(OFFICE / "map_info.csv"))


@pytest.fixture
def navigation(world):
    nav = Navigation(world)
    nav.start()
    nav.new_route(LEFT, 0.0)
    return nav


def situation(now=0.0, people=(), said=(), arrived=False):
    return Context(now, Pose2D(-8.5, 8.0, -1.57), tuple(people), arrived, tuple(understand(s) for s in said))


def somebody(name="Ann", distance=2.0, in_need=False):
    return Person(name, -8.5 + distance, 8.0, distance, True, in_need)


def deviate(nav, now=1.0):
    nav.world.place("chair_2", (-8.5, 7.2))
    nav.new_route(MIDDLE, now)


# -- level 1: what ---------------------------------------------------------

def test_on_the_route_the_explanation_is_trivial(navigation):
    assert navigation.choose().kind == ON_ROUTE


def test_what_was_moved_into_the_route_causes_a_global_deviation(navigation):
    deviate(navigation)
    target = navigation.choose()
    assert (target.kind, target.scope, [o.name for o in target.causes]) == (DEVIATION, GLOBAL, ["chair_2"])
    navigation.robot_at(Pose2D(-8.9, 8.9, 0.0))
    assert not navigation.is_over(target)
    navigation.robot_at(Pose2D(-6.5, 4.0, -1.57))
    assert navigation.is_over(target)


def test_a_failure_goes_before_a_deviation_and_ends_with_a_new_route(navigation):
    deviate(navigation)
    navigation.world.place("human_4", (-6.9, 4.15))
    navigation.world.place("human_5", (-6.25, 4.15))
    for now in (2.0, 3.0, 4.0):  # the planner tries again and again
        navigation.no_route(now)
    target = navigation.choose()
    assert (target.kind, target.scope, target.since) == (FAILURE, GLOBAL, 2.0)
    assert {o.name for o in target.causes} == {"human_4", "human_5"}
    assert navigation.asked_for(ON_ROUTE, None, Pose2D(-6.5, 5.6, -1.57), 4.5) == target  # it does not follow its route
    navigation.new_route(MIDDLE, 5.0)
    assert navigation.is_over(target)


def test_the_local_planner_fails_and_deviates(navigation):
    navigation.robot_at(Pose2D(-8.5, 7.0, -1.57))
    navigation.no_motion(1.0)
    failure = navigation.choose()
    assert (failure.kind, failure.scope, [o.name for o in failure.causes]) == (FAILURE, LOCAL, ["chair_2"])
    navigation.new_route(LEFT, 2.0)
    assert not navigation.is_over(failure)  # a new route does not help as long as the robot cannot move
    navigation.robot_at(Pose2D(-8.5, 6.6, -1.57))
    assert navigation.is_over(failure)
    aside = line((-8.5, 7.0), (-8.0, 6.0))
    navigation.local_plan(aside, Pose2D(-8.5, 7.0, -1.57), 3.0)
    assert navigation.choose().kind == ON_ROUTE  # for a moment only
    navigation.local_plan(aside, Pose2D(-8.5, 7.0, -1.57), 4.0)
    target = navigation.choose()
    assert (target.kind, target.scope, len(target.causes)) == (DEVIATION, LOCAL, 1)
    navigation.local_plan(line((-8.5, 6.0), (-8.5, 5.0)), Pose2D(-8.5, 6.0, -1.57), 5.0)
    assert navigation.is_over(target)


def test_the_whole_route_is_explained_when_it_is_completed(navigation):
    deviate(navigation)
    for x, y in MIDDLE[::4]:
        navigation.robot_at(Pose2D(x, y, 0.0))
        if y < 5 and not navigation.paused:  # the robot attends to a person on its way
            navigation.paused = True
            navigation.go_on()
    navigation.arrive(30.0)
    target = navigation.choose()
    assert (target.kind, target.scope, target.complete) == (OPTIMALITY, GLOBAL, True)
    assert math.dist(navigation.completed[0], START) < 0.1 and math.dist(navigation.completed[-1], GOAL) < 0.3
    words = text.statement(target, None, ["bookshelf_1"])
    assert words.startswith("I took the way past bookshelf_1.") and words.endswith("but chair_2 blocked it.")


def test_a_longer_route_is_explained_by_what_blocks_the_shorter_one(world):
    world.place("chair_2", (-8.5, 7.2))
    contrast = compare_routes(MIDDLE, world)
    assert [o.name for o in contrast.blocked_by] == ["chair_2"]
    assert contrast.longer_by < 0


def test_a_shorter_route_is_compared_with_the_next_best_one(world):
    contrast = compare_routes(LEFT, world)
    assert contrast.other is not None and not contrast.blocked_by and contrast.longer_by > 0


def test_a_turn_is_compared_with_driving_ahead():
    poses = np.zeros((2, 2))
    ahead = Motion(0.5, 0.0, 90.0, {"PathDist": 10.0, "BaseObstacle": 80.0}, poses)
    turn = Motion(0.4, 0.6, 35.0, {"PathDist": 15.0, "BaseObstacle": 20.0}, poses)
    contrast = compare_motions([ahead, turn], 1)
    assert (contrast.other, contrast.criterion) == (ahead, "BaseObstacle")
    crash = Motion(0.5, 0.0, -1.0, {"PathDist": 10.0, "BaseObstacle": -1.0}, poses)
    assert compare_motions([crash, turn], 1).criterion == "BaseObstacle"


# -- level 2: when ---------------------------------------------------------

def test_a_need_takes_two_ways_to_signal_it():
    needs, person = NeedDetector(), somebody()
    needs.signal("Ann", GESTURE, 0.0)
    assert not needs.in_need(person, 0.0)
    needs.signal("Ann", TONE, 1.0)
    assert needs.in_need(person, 1.0)
    assert not needs.in_need(somebody(distance=5.0), 1.0)
    needs.fulfilled("Ann")
    assert not needs.in_need(person, 1.0)


def test_a_look_has_to_last():
    needs, person = NeedDetector(), somebody()
    needs.signal("Ann", GESTURE, 0.0)
    needs.see([person], 0.0)
    assert not needs.in_need(person, 0.5)
    needs.see([person], 1.0)
    assert needs.in_need(person, 1.0)


@pytest.mark.parametrize("strategy, people, expected", [
    (timing.EVERY_STEP, [], timing.EVERY_STEP),
    (timing.HUMAN_DETECTED, [somebody()], timing.HUMAN_DETECTED),
    (timing.HUMAN_DETECTED, [somebody(distance=5.0)], None),
    (timing.HUMAN_IN_NEED, [somebody()], None),
    (timing.HUMAN_IN_NEED, [somebody(in_need=True)], timing.HUMAN_IN_NEED),
    (timing.HUMAN_ASKS, [somebody(in_need=True)], None),
    (timing.AUTO, [somebody(), somebody("Ben", in_need=True)], timing.HUMAN_IN_NEED),
])
def test_the_moment(strategy, people, expected):
    occasion = timing.Timing(strategy).occasion(Target(ON_ROUTE, GLOBAL), situation(people=people))
    assert (occasion and occasion.timing) == expected


def test_a_person_gets_each_explanation_once(navigation):
    hixron = HiXRoN(navigation, "the kitchen", timing.HUMAN_DETECTED)
    assert hixron.step(situation(0.0, [somebody()])).begun.target.kind == ON_ROUTE
    assert hixron.step(situation(5.0, [somebody()])).ended is not None
    assert hixron.step(situation(6.0, [somebody()])).begun is None
    deviate(navigation, 7.0)
    assert hixron.step(situation(7.0, [somebody()])).begun.target.kind == DEVIATION


# -- level 3: how ----------------------------------------------------------

def test_the_representation_follows_the_situation():
    near, far = situation(people=[somebody()]), situation()
    failure = Target(FAILURE, GLOBAL)
    assert representation.choose(failure, near, "Ann") == set(REPRESENTATIONS)
    assert representation.choose(failure, far, None) == {VISUAL, TEXTUAL}
    assert representation.choose(Target(ON_ROUTE, GLOBAL), near, "Ann") == {TEXTUAL, VERBAL}


def test_a_wish_goes_before_the_parameter():
    fixed = representation.parse("verbal+expressive")
    assert fixed == {VERBAL, EXPRESSIVE}
    assert representation.choose(Target(FAILURE, GLOBAL), situation(), None, fixed=fixed) == fixed
    assert representation.choose(Target(FAILURE, GLOBAL), situation(), None, frozenset({VISUAL}), fixed) == {VISUAL}
    with pytest.raises(ValueError):
        representation.parse("sung")


# -- level 4: how long, and the framework as a whole -----------------------

def test_the_explanation_of_a_failure_lasts_as_long_as_the_failure(navigation):
    hixron = HiXRoN(navigation, "the kitchen", timing.EVERY_STEP)
    navigation.no_route(1.0)
    assert hixron.step(situation(1.0)).begun.target.kind == FAILURE
    assert hixron.step(situation(30.0)).ended is None
    navigation.new_route(LEFT, 31.0)
    assert hixron.step(situation(31.0)).begun.target.kind == ON_ROUTE


def test_the_robot_interrupts_its_way_for_a_person_in_need(navigation):
    hixron = HiXRoN(navigation, "the kitchen")
    ann = somebody(in_need=True)
    deviate(navigation, 0.5)
    assert hixron.step(situation(1.0, [ann])).approach == "Ann"
    assert hixron.step(situation(2.0, [ann])).begun is None
    e = hixron.step(situation(3.0, [ann], arrived=True)).begun
    assert e.duration == duration.NEED_FULFILLED and e.partial and e.text.endswith(text.ANSWERED)
    more = hixron.step(situation(5.0, [ann], ["No, I do not understand."], True)).begun
    assert more.detailed and more.duration == duration.NEED_FULFILLED
    last = hixron.step(situation(8.0, [ann], ["Yes, thank you."], True))
    assert last.ended == more and last.resume


def test_a_person_in_need_gets_the_same_explanation_once(navigation):
    hixron = HiXRoN(navigation, "the kitchen", duration_strategy=duration.ACTION_FINISHED)
    ann, ben = somebody(in_need=True), somebody("Ben", 1.0, True)
    deviate(navigation, 0.5)
    assert hixron.step(situation(1.0, [ann])).begun.target.kind == DEVIATION
    assert hixron.step(situation(1.5, [ann])).begun is None
    assert hixron.step(situation(2.0, [ann, ben])).begun.occasion.recipient == "Ben"


def test_a_dialogue_goes_on_until_the_person_ends_it(navigation):
    hixron, ann = HiXRoN(navigation, "the kitchen", timing.HUMAN_ASKS), somebody()
    assert hixron.step(situation(0.0, [ann])).begun is None
    first = hixron.step(situation(1.0, [ann], ["Why do you take this route?"])).begun
    assert (first.target.kind, first.duration) == (OPTIMALITY, duration.DIALOGUE_ENDED)
    second = hixron.step(situation(6.0, [ann], ["Can you show me more details?"])).begun
    assert second.target.kind == OPTIMALITY and second.detailed and second.representations == {VISUAL}
    assert hixron.step(situation(15.0, [ann])).ended is None
    assert hixron.step(situation(16.0, [ann], ["Thank you."])).ended == second


def test_a_dialogue_ends_when_the_person_is_silent_or_gone(navigation):
    for people, now in (([somebody()], 1.0 + duration.SILENCE_S + 0.1), ([somebody(distance=6.0)], 6.0)):
        hixron = HiXRoN(navigation, "the kitchen")
        hixron.step(situation(1.0, [somebody()], ["Where are you going?"]))
        assert hixron.step(situation(now, people)).ended is not None


@pytest.mark.parametrize("said, kind, target, scope", [
    ("Why do you take this route?", dialogue.QUESTION, OPTIMALITY, GLOBAL),
    ("Why this route?", dialogue.QUESTION, OPTIMALITY, GLOBAL),
    ("Why do you turn here?", dialogue.QUESTION, DEVIATION, LOCAL),
    ("Why did you stop?", dialogue.QUESTION, FAILURE, None),
    ("What are you doing?", dialogue.QUESTION, ON_ROUTE, None),
    ("Why?", dialogue.QUESTION, None, None),
    ("No, thank you.", dialogue.GOODBYE, None, None),
    ("No.", dialogue.NOT_SATISFIED, None, None),
    ("I see.", dialogue.SATISFIED, None, None),
])
def test_what_people_say(said, kind, target, scope):
    u = understand(said)
    assert (u.kind, u.target, u.scope) == (kind, target, scope)


def test_every_target_has_words(navigation):
    chair, ann = (navigation.world.ontology.by_name(n) for n in ("chair_2", "human_4"))
    assert "could you please move" in text.statement(Target(FAILURE, GLOBAL, (ann,)), "the kitchen", [])
    for t in (Target(FAILURE, LOCAL, (chair,)), Target(DEVIATION, GLOBAL, (chair, ann)),
              Target(DEVIATION, LOCAL, (chair,)), Target(ON_ROUTE, GLOBAL), Target(OPTIMALITY, LOCAL)):
        for detailed in (False, True):
            words = text.statement(t, "the kitchen", ["table 1"], detailed)
            assert words[0].isupper() and words.endswith(".") and "None" not in words
