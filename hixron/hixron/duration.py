"""Level 4: how long to explain.

* ``action_finished``: until the action that is explained is finished. This is the default.
* ``need_fulfilled``: until the person in need is satisfied. The robot interrupts its way for them.
* ``dialogue_ended``: until the person ends the dialogue, or turns away from it.
* ``auto``: the strategy follows from what made the robot explain.
"""

from __future__ import annotations

from . import timing
from .context import SOCIAL_M, Context
from .target import Navigation, Target

ACTION_FINISHED, NEED_FULFILLED, DIALOGUE_ENDED = "action_finished", "need_fulfilled", "dialogue_ended"
AUTO = "auto"
DURATIONS = (ACTION_FINISHED, NEED_FULFILLED, DIALOGUE_ENDED, AUTO)
#: every explanation stays for at least this long, so that it can be read or heard, in seconds
SHORTEST_S = 4.0
#: a person who has said nothing for this long has left the dialogue, in seconds
SILENCE_S = 12.0


def choose(strategy: str, occasion: str) -> str:
    if strategy != AUTO:
        return strategy
    return {timing.HUMAN_IN_NEED: NEED_FULFILLED, timing.HUMAN_ASKS: DIALOGUE_ENDED}.get(occasion, ACTION_FINISHED)


def is_over(duration: str, target: Target, navigation: Navigation, context: Context, recipient: str | None,
            since: float, last_said: float, satisfied: bool) -> bool:
    """Whether an explanation that is given ``since`` a moment has to end now."""
    if satisfied:
        return True
    if context.now - since < SHORTEST_S:
        return False
    if duration == ACTION_FINISHED:
        return navigation.is_over(target)
    person = context.person(recipient)
    if person is not None and person.distance > SOCIAL_M:
        return True
    return context.now - max(since, last_said) > SILENCE_S
