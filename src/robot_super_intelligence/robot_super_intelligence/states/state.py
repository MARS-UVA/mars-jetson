"""States report completion through callbacks rather than polling."""

from abc import ABC, abstractmethod


class State(ABC):
    outcomes = frozenset()

    def setup(self, io):
        """Create subscriptions and publishers once per run, before any state starts.

        ``io`` is a StateIO. Keep a reference to use its timers and output
        lease from start(); everything it creates is cleaned up for you.
        """

    def enter(self):
        """Reset per-invocation data; state objects are reused across cycles."""

    @abstractmethod
    def start(self, dispatch, on_complete):
        """Call on_complete with a declared Outcome when finished; never block."""

    def cancel(self):
        """Release local work; the manager cancels the dispatched child action."""
