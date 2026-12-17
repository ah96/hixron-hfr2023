"""Level 3: how to explain.

* ``visual``: a picture on the map, for a screen.
* ``textual``: written words, for a screen.
* ``verbal``: the same words spoken aloud.
* ``expressive``: the robot turns its head to the cause and gives a light signal.

Any combination of them is a hybrid explanation. ``auto`` chooses one from the situation.
"""

from __future__ import annotations

from .context import SOCIAL_M, Context
from .target import ON_ROUTE, Target

VISUAL, TEXTUAL, VERBAL, EXPRESSIVE = "visual", "textual", "verbal", "expressive"
REPRESENTATIONS = (VISUAL, TEXTUAL, VERBAL, EXPRESSIVE)
AUTO = "auto"


def parse(text: str) -> frozenset[str] | None:
    """``visual+textual`` as a set of representations. ``None`` for ``auto``."""
    if text == AUTO:
        return None
    chosen = frozenset(part.strip() for part in text.split("+"))
    if not chosen <= set(REPRESENTATIONS):
        raise ValueError(f"'{text}' is neither 'auto' nor a combination of {', '.join(REPRESENTATIONS)} with '+'")
    return chosen


def choose(target: Target, context: Context, recipient: str | None, wish: frozenset[str] = frozenset(),
           fixed: frozenset[str] | None = None) -> frozenset[str]:
    """The representations of an explanation.

    A wish of the person goes first. Without one, a person in the social zone hears and sees the
    robot itself, so it speaks and shows its attention. The picture and the written words are for
    whoever looks at a screen. That the robot follows its route needs no more than words.
    """
    if wish:
        return wish
    if fixed is not None:
        return fixed
    person = context.person(recipient)
    near = person is not None and person.distance <= SOCIAL_M
    if target.kind == ON_ROUTE:
        return frozenset({TEXTUAL, VERBAL}) if near else frozenset({TEXTUAL})
    return frozenset(REPRESENTATIONS) if near else frozenset({VISUAL, TEXTUAL})
