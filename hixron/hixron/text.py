"""The words of an explanation, spoken or written.

The robot speaks of itself in the first person. The short form answers the question in
one or two sentences, the detailed one adds what the robot knows beyond that.
"""

from __future__ import annotations

from collections.abc import Sequence

from .alternatives import MotionContrast, RouteContrast
from .target import DEVIATION, FAILURE, GLOBAL, LOCAL, OPTIMALITY, Target

ANSWERED = "Does this answer your question?"
#: what speaks for a motion, by the criterion of the local planner
_CRITERIA = {
    "BaseObstacle": "it keeps more distance to {near}",
    "ObstacleFootprint": "it keeps more distance to {near}",
    "PathAlign": "it keeps me in line with my route",
    "PathDist": "it keeps me closer to my route",
    "GoalAlign": "it points me towards my goal",
    "GoalDist": "it brings me closer to my goal",
    "RotateToGoal": "it turns me to the direction I need at my goal",
    "Oscillation": "it avoids going back and forth",
}


def listed(names: Sequence[str]) -> str:
    """``a``, ``a and b``, ``a, b and c``."""
    return " and ".join(filter(None, (", ".join(names[:-1]), names[-1]))) if names else ""


def _past(names: Sequence[str]) -> str:
    return f" past {listed(names)}" if names else ""


def _way(names: Sequence[str], otherwise: str) -> str:
    return f"the way past {listed(names)}" if names else otherwise


def statement(target: Target, goal: str | None, route: Sequence[str], detailed: bool = False,
              partial: bool = False) -> str:
    """The explanation in words.

    ``goal`` names the goal of the robot, or is ``None`` without one. ``route`` names the furniture
    along its route. An explanation is ``partial`` if the robot has aborted what it explains.
    """
    if target.kind == FAILURE:
        words = _failure(target, goal, detailed)
    elif target.kind == DEVIATION:
        words = _deviation(target, route, detailed)
    elif target.kind == OPTIMALITY and target.scope == GLOBAL:
        words = _best_route(target, route, detailed)
    elif target.kind == OPTIMALITY:
        words = _best_motion(target, detailed)
    elif goal is None:
        words = "I have no goal at the moment."
    else:
        words = f"I am following my route to {goal}."
        if detailed and route:
            words += f" It leads{_past(route)}."
    if partial:
        words = f"I can only explain a part of it, since I have stopped in the middle of it. {words}"
    return words


def _failure(target: Target, goal: str, detailed: bool) -> str:
    people = [o.label for o in target.causes if o.human]
    things = [o.label for o in target.causes if not o.human]
    if target.scope == GLOBAL:
        words = f"I have stopped, because I find no route to {goal}."
    else:
        words = "I have stopped. My route goes on, but I find no way to move along it here."
    if target.causes:
        words += f" {listed(things + people)} {'is' if len(target.causes) == 1 else 'are'} in my way."
    if people:
        words += f" {listed(people)}, could you please move?"
    if detailed:
        words += " I look for a way every second and drive on as soon as there is one."
    return words


def _deviation(target: Target, route: Sequence[str], detailed: bool) -> str:
    cause = listed([o.label for o in target.causes])
    if target.scope == LOCAL:
        words = f"I leave my route a little, to keep my distance to {cause}."
        return words + " I return to it as soon as I am past." if detailed else words
    words = f"I have changed my route, because {cause} {'is' if len(target.causes) == 1 else 'are'} in the way."
    if detailed and route:
        words += f" My new route leads{_past(route)}."
    return words


def _best_route(target: Target, route: Sequence[str], detailed: bool) -> str:
    c: RouteContrast = target.contrast
    take, is_, would, blocks, has = ("took", "was", "would have been", "blocked", "had") if target.complete else (
        "take", "is", "would be", "blocks", "has")
    way = _way(route, "this way")
    if c.other is None:
        return f"I {take} {way}, because it {is_} the only one."
    other = _way(c.other_passes, "the other way")
    if c.blocked_by:
        blocked = [o.label for o in c.blocked_by]
        words = f"I {take} {way}. {other[0].upper()}{other[1:]} {would} shorter, but " \
                f"{listed(blocked)} {'block' if len(blocked) > 1 and not target.complete else blocks} it."
    elif c.longer_by > 0:
        words = f"I {take} {way}, because it {is_} {c.longer_by:.1f} metres shorter than {other}."
    else:
        words = f"I {take} {way}, because it {has} more free space than {other}."
    if detailed:
        words += f" On my way I {'kept' if target.complete else 'keep'} at least {c.clearance[0]:.1f} metres to every obstacle."
    return words


def _best_motion(target: Target, detailed: bool) -> str:
    c: MotionContrast | None = target.contrast
    if c is None:
        return "I am not moving, so there is no motion to compare."
    chosen, other = (_motion(m) for m in (c.chosen, c.other))
    near = target.causes[0].label if target.causes else "the obstacles"
    reason = _CRITERIA.get(c.criterion, f"it is rated better by the criterion {c.criterion}").format(near=near)
    words = f"I {chosen} instead of {_gerund(other)}, because {reason}."
    if detailed:
        words += " The other motion would bring me too close to an obstacle." if c.other.forbidden else \
                 f" My planner rates the two motions with {c.chosen.total:.0f} and {c.other.total:.0f}, and less is better."
    return words


def _motion(m) -> str:
    if m.forward <= 0.05:
        return "stand" if abs(m.turn) < 0.1 else f"turn {'left' if m.turn > 0 else 'right'} on the spot"
    if abs(m.turn) < 0.1:
        return "drive straight ahead"
    return f"drive to the {'left' if m.turn > 0 else 'right'}"


def _gerund(motion: str) -> str:
    verb, _, rest = motion.partition(" ")
    return f"{ {'drive': 'driving', 'turn': 'turning', 'stand': 'standing'}[verb]} {rest}".strip()
