"""Level 2: when to explain, and to whom.

* ``every_step``: an explanation is ready at every time step. It is not meant for anybody in particular.
* ``human_detected``: somebody is in the social zone of the robot. Each person gets each explanation once.
* ``human_in_need``: somebody in the social zone signals that they need an explanation.
* ``human_asks``: somebody asks a question.
* ``auto``: the strategy follows from the situation. A question goes first, then a need, then a detected person.
"""

from __future__ import annotations

from dataclasses import dataclass

from .context import SOCIAL_M, Context
from .target import Target

EVERY_STEP, HUMAN_DETECTED, HUMAN_IN_NEED, HUMAN_ASKS = "every_step", "human_detected", "human_in_need", "human_asks"
AUTO = "auto"
TIMINGS = (EVERY_STEP, HUMAN_DETECTED, HUMAN_IN_NEED, HUMAN_ASKS, AUTO)


@dataclass(frozen=True)
class Occasion:
    """A moment to explain."""

    #: the strategy that has found it
    timing: str
    #: name of the person who receives the explanation, or ``None``
    recipient: str | None = None


class Timing:

    def __init__(self, strategy: str = AUTO) -> None:
        self.strategy = strategy
        #: who has received which explanation
        self._told: set[tuple[str | None, tuple]] = set()

    @property
    def answers_questions(self) -> bool:
        return self.strategy in (HUMAN_ASKS, AUTO)

    def occasion(self, target: Target, context: Context) -> Occasion | None:
        """Whether a target is explained now. Questions are not handled here, since they choose their own target."""
        if self.strategy in (HUMAN_IN_NEED, AUTO):
            needy = min((p for p in context.people if p.in_need), key=lambda p: p.distance, default=None)
            if needy is not None:
                return Occasion(HUMAN_IN_NEED, needy.name)
        if self.strategy in (HUMAN_DETECTED, AUTO):
            new = [p for p in context.people if p.distance <= SOCIAL_M and (p.name, target.key) not in self._told]
            if new:
                return Occasion(HUMAN_DETECTED, min(new, key=lambda p: p.distance).name)
        if self.strategy == EVERY_STEP:
            return Occasion(EVERY_STEP)
        return None

    def told(self, target: Target, context: Context, recipient: str | None) -> None:
        """Everybody in the social zone has received the explanation, not only the one it was meant for."""
        self._told.add((recipient, target.key))
        self._told.update((p.name, target.key) for p in context.people if p.distance <= SOCIAL_M)
