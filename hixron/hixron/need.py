"""Whether a person needs an explanation, from what they signal.

A single signal is not enough: a person who looks at the robot may only be curious. A
person is in need of an explanation if they signal it in at least two different ways
within a short time, and if they are in the social zone of the robot.
"""

from __future__ import annotations

from .context import SOCIAL_M, Person

#: ways to signal a need: to look at the robot, to gesture, and to speak in an uncertain tone
GAZE, GESTURE, TONE = "gaze", "gesture", "tone"
MODALITIES = (GAZE, GESTURE, TONE)
#: how many different ones are needed
NEEDED = 2
#: how long a signal counts, in seconds
SIGNAL_S = 6.0
#: a person has to look at the robot for this long, in seconds
GAZE_S = 1.0


class NeedDetector:

    def __init__(self) -> None:
        self._signals: dict[str, dict[str, float]] = {}
        self._looks_since: dict[str, float] = {}

    def signal(self, person: str, modality: str, now: float) -> None:
        """A gesture or a tone was recognised."""
        if modality in MODALITIES:
            self._signals.setdefault(person, {})[modality] = now

    def see(self, people: list[Person], now: float) -> None:
        """The gaze follows from the direction in which a person faces."""
        for p in people:
            if not (p.faces_robot and p.distance <= SOCIAL_M):
                self._looks_since.pop(p.name, None)
            elif now - self._looks_since.setdefault(p.name, now) >= GAZE_S:
                self.signal(p.name, GAZE, now)

    def in_need(self, person: Person, now: float) -> bool:
        recent = [m for m, t in self._signals.get(person.name, {}).items() if now - t <= SIGNAL_S]
        return person.distance <= SOCIAL_M and len(recent) >= NEEDED

    def fulfilled(self, person: str) -> None:
        """The person has had their explanation, so what they signalled before does not count any more."""
        self._signals.pop(person, None)
        self._looks_since.pop(person, None)
