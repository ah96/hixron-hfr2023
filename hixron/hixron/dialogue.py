"""What a person says to the explanation system.

A question is recognised by its key words. It can name the target, the scope and the
representation of the explanation it asks for. What it leaves open follows from the
situation, or from the explanation before it.
"""

from __future__ import annotations

import re
from dataclasses import dataclass

from .representation import EXPRESSIVE, TEXTUAL, VERBAL, VISUAL
from .target import DEVIATION, FAILURE, GLOBAL, LOCAL, ON_ROUTE, OPTIMALITY

#: kinds of things people say
QUESTION, SATISFIED, NOT_SATISFIED, GOODBYE = "question", "satisfied", "not_satisfied", "goodbye"

_GOODBYE = r"\b(thanks|thank you|bye|goodbye|that is all|that's all|enough|stop explaining)\b"
_SATISFIED = r"^\s*(yes|i see|i understand|understood|got it|ok|okay)\b"
_NOT_SATISFIED = r"^\s*(no|not really|i do not understand|i don't understand)\b"
_MORE = r"\b(more|detail|details|detailed|elaborate|exactly)\b"
_TARGETS = (
    (OPTIMALITY, r"\bwhy\b.*\b(this|that) (route|path|way|motion|turn)\b|\b(best|better|shorter|shortest|optimal)\b"),
    (FAILURE, r"\b(stop|stopped|stand|standing|stuck|wait|waiting|fail|failed|blocked|not moving)\b"),
    (DEVIATION, r"\b(change|changed|leave|left|other|another|different|deviate|deviated|detour|swerve|avoid|turn|turned)\b"),
    (ON_ROUTE, r"\b(where|what) (are|do) you (doing|going|do|go)\b"),
)
_SCOPES = ((LOCAL, r"\b(here|right now|just now|motion|swerve|move|moving like)\b"), (GLOBAL, r"\b(route|path|way|whole)\b"))
_REPRESENTATIONS = ((VISUAL, r"\b(show|picture|map|(can|could|may) i see|let me see)\b"), (TEXTUAL, r"\b(write|written|text|read)\b"),
                    (VERBAL, r"\b(say|speak|aloud|tell)\b"), (EXPRESSIVE, r"\b(point|look at|signal|light)\b"))


@dataclass(frozen=True)
class Utterance:
    """Something a person said, as far as it was understood."""

    kind: str
    text: str = ""
    #: level 1: what the person wants to have explained
    target: str | None = None
    scope: str | None = None
    #: level 3: how they want to have it explained
    representations: frozenset[str] = frozenset()
    #: whether they want to know more than the short explanation
    detailed: bool = False


def _first(table, text: str) -> str | None:
    return next((name for name, pattern in table if re.search(pattern, text)), None)


def understand(text: str) -> Utterance:
    said = text.lower().strip()
    target = _first(_TARGETS, said)
    wish = frozenset(name for name, pattern in _REPRESENTATIONS if re.search(pattern, said))
    detailed = re.search(_MORE, said) is not None
    if target is None and not wish and not detailed:
        # "No, thank you." ends a dialogue, so a goodbye is looked for first
        for kind, pattern in ((GOODBYE, _GOODBYE), (NOT_SATISFIED, _NOT_SATISFIED), (SATISFIED, _SATISFIED)):
            if re.search(pattern, said):
                return Utterance(kind, text)
    return Utterance(QUESTION, text, target, _first(_SCOPES, said), wish, detailed)
