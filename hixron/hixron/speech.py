"""Verbal explanations: turns words into speech with a command of the operating system."""

from __future__ import annotations

import shlex
import shutil
import subprocess


class Speaker:

    def __init__(self, command: str) -> None:
        self._command = shlex.split(command)
        #: whether the command exists on this computer
        self.available = bool(self._command) and shutil.which(self._command[0]) is not None
        self._speaking: subprocess.Popen | None = None

    def say(self, text: str) -> None:
        """Speak, and leave off whatever is being said."""
        self.stop()
        if self.available:
            self._speaking = subprocess.Popen([*self._command, text], stdout=subprocess.DEVNULL,
                                              stderr=subprocess.DEVNULL)

    def stop(self) -> None:
        if self._speaking is not None and self._speaking.poll() is None:
            self._speaking.terminate()
        self._speaking = None
