"""HiXRoN: the four levels, one after the other.

``HiXRoN.step`` is called at every time step with the situation of this moment. It decides whether
an explanation begins or ends, and whether the robot has to interrupt its way for a person. The
steps in the comments are those of the architecture:

1. take in the state of the robot, its navigation, the room and the people,
2. choose the target and the scope,
3. choose the moment and the recipient,
4. choose the representation,
5. choose the duration,
6. hand the explanation to the interface,
7. start again when the person asks another question.
"""

from __future__ import annotations

from dataclasses import dataclass, replace

from . import duration, representation, text, timing
from .context import Context
from .dialogue import GOODBYE, NOT_SATISFIED, QUESTION, SATISFIED, Utterance
from .target import DEVIATION, FAILURE, Navigation, Target
from .timing import EVERY_STEP, HUMAN_ASKS, HUMAN_IN_NEED, Occasion, Timing


@dataclass(frozen=True)
class Explanation:
    """A complete explanation: what, when, how and how long."""

    target: Target
    occasion: Occasion
    representations: frozenset[str]
    duration: str
    text: str
    since: float
    detailed: bool = False
    partial: bool = False


@dataclass(frozen=True)
class Step:
    """What has to be done after a time step."""

    ended: Explanation | None = None
    begun: Explanation | None = None
    #: name of the person the robot has to turn to, interrupting its way
    approach: str | None = None
    #: whether the robot has to go on with its way
    resume: bool = False


class HiXRoN:

    def __init__(self, navigation: Navigation, goal: str, timing_strategy: str = timing.AUTO,
                 representations: frozenset[str] | None = None, duration_strategy: str = duration.AUTO) -> None:
        self.navigation = navigation
        self.goal = goal
        self.timing = Timing(timing_strategy)
        self._representations = representations
        self._duration = duration_strategy
        self.current: Explanation | None = None
        #: the target and the occasion of an explanation that waits until the robot is at the person
        self._approaching: tuple[Target, Occasion] | None = None
        self._last_said = 0.0

    def step(self, context: Context) -> Step:
        satisfied = False
        for said in context.said:
            self._last_said = context.now
            if said.kind == QUESTION and self.timing.answers_questions:
                return self._answer(said, context)
            if said.kind == NOT_SATISFIED and self.current is not None:
                return self._answer(replace(said, detailed=True), context)
            satisfied = satisfied or said.kind in (SATISFIED, GOODBYE)
        if self._approaching is not None:
            return self._wait_until_arrived(context)
        target = self.navigation.choose()
        occasion = self.timing.occasion(target, context) if target is not None else None
        if self.current is None:
            return self._begin(target, occasion, context) if occasion is not None else Step()
        if occasion is not None and self._goes_before_current(target, occasion):
            return self._begin(target, occasion, context)
        if self._is_over(target, context, satisfied):
            return self._end()
        return Step()

    # -- beginning ---------------------------------------------------------

    def _goes_before_current(self, target: Target, occasion: Occasion) -> bool:
        """Whether a new explanation replaces the one that is given now."""
        if self.current.duration != duration.ACTION_FINISHED:
            return False  # a person is being attended to
        new = target.key != self.current.target.key
        if occasion.timing == HUMAN_IN_NEED:
            return new or occasion.recipient != self.current.occasion.recipient
        return new and (
            target.kind in (FAILURE, DEVIATION) or occasion.timing == EVERY_STEP)

    def _begin(self, target: Target, occasion: Occasion, context: Context) -> Step:
        lasts = duration.choose(self._duration, occasion.timing)
        if lasts == duration.NEED_FULFILLED and occasion.recipient is not None:
            self._approaching = target, occasion
            self.navigation.paused = True
            ended, self.current = self.current, None
            return Step(ended=ended, approach=occasion.recipient)
        return self._give(target, occasion, lasts, context)

    def _wait_until_arrived(self, context: Context) -> Step:
        if not context.arrived:
            return Step()
        (target, occasion), self._approaching = self._approaching, None
        return self._give(target, occasion, duration.NEED_FULFILLED, context, partial=not target.complete)

    def _give(self, target: Target, occasion: Occasion, lasts: str, context: Context,
              wish: frozenset[str] = frozenset(), detailed: bool = False, partial: bool = False) -> Step:
        route = self.navigation.route if self.navigation.route is not None else self.navigation.completed
        passed = [o.label for o in self.navigation.world.passed(route)] if route is not None else []
        goal = self.goal if self.navigation.driving else None
        words = text.statement(target, goal, passed, detailed, partial)
        if lasts == duration.NEED_FULFILLED:
            words = f"{words} {text.ANSWERED}"
        how = representation.choose(target, context, occasion.recipient, wish, self._representations)
        ended = self.current
        self.current = Explanation(target, occasion, how, lasts, words, context.now, detailed, partial)
        self.timing.told(target, context, occasion.recipient)
        return Step(ended=ended, begun=self.current)

    def _answer(self, question: Utterance, context: Context) -> Step:
        """Step 7: the person decides on the levels that their question names."""
        before, self._approaching = self.current, None
        follows_up = before is not None and question.target is None and question.scope is None
        if follows_up:
            target = before.target
        else:
            target = self.navigation.asked_for(question.target, question.scope, context.robot, context.now)
        nearest = context.nearest()
        recipient = before.occasion.recipient if follows_up else nearest.name if nearest is not None else None
        wish = question.representations or (before.representations if follows_up else frozenset())
        lasts = duration.NEED_FULFILLED if self.navigation.paused else duration.choose(self._duration, HUMAN_ASKS)
        return self._give(target, Occasion(HUMAN_ASKS, recipient), lasts, context, wish, question.detailed)

    # -- ending ------------------------------------------------------------

    def _is_over(self, target: Target | None, context: Context, satisfied: bool) -> bool:
        now = self.current
        if now.occasion.timing == EVERY_STEP:
            return target is None
        return duration.is_over(now.duration, now.target, self.navigation, context, now.occasion.recipient, now.since,
                                self._last_said, satisfied)

    def _end(self) -> Step:
        ended, self.current = self.current, None
        return Step(ended=ended, resume=self.navigation.paused)
