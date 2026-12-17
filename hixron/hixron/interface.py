"""The explanation interface in a terminal: prints each explanation and takes questions.

    ros2 run hixron interface                              # a dialogue, until Ctrl-D
    ros2 run hixron interface "Why do you take this way?"  # one question
"""

from __future__ import annotations

import json
import sys
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

#: how long a single question waits for its answer, in seconds
PATIENCE_S = 10.0


class Interface(Node):

    def __init__(self) -> None:
        super().__init__("explanation_interface")
        self.answered = threading.Event()
        self._ask = self.create_publisher(String, "/questions", 10)
        self.create_subscription(String, "/explanation", self._on_explanation, 10)

    def _on_explanation(self, msg: String) -> None:
        """Prints the words in any case, and names the representations, since a terminal cannot show them all."""
        e = json.loads(msg.data)
        if e["explanation"] == "begins":
            print(f"robot ({', '.join(e['representation'])}): {e['text']}", flush=True)
            self.answered.set()

    def ask(self, question: str) -> None:
        end = time.monotonic() + PATIENCE_S
        while self._ask.get_subscription_count() == 0 and time.monotonic() < end:
            time.sleep(0.1)
        self.answered.clear()
        self._ask.publish(String(data=question))


def main() -> None:
    rclpy.init()
    node = Interface()
    spinning = threading.Thread(target=_spin, args=(node,), daemon=True)
    spinning.start()
    question = " ".join(sys.argv[1:])
    try:
        if question:
            node.ask(question)
            if not node.answered.wait(PATIENCE_S):
                print("no answer", file=sys.stderr)
        else:
            for line in sys.stdin:
                if line.strip():
                    node.ask(line.strip())
    except KeyboardInterrupt:
        pass
    rclpy.try_shutdown()
    spinning.join(2.0)


def _spin(node: Node) -> None:
    try:
        rclpy.spin(node)
    except (ExternalShutdownException, RuntimeError):
        pass
