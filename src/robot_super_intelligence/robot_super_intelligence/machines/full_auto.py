"""Run three Bruno excavation cycles and finish at the final dump."""

from copy import deepcopy

from autonomy_msgs.action import Dig

from .berm_machine import BermMachine
from ..outcomes import Outcome
from ..states import (
    AlignToBerm, BrunoEarlyDump, BrunoTraverseToExcavation, DisableBermObstacle,
    EnableBermObstacle, Excavate, RaiseArmsFully, RunEnd, TraverseToConstruction,
    TraverseToStart,
)
from ..states.bruno_berm import BrunoEnterBerm, BrunoExitBerm, berm_approach


class FullAutoMachine(BermMachine):
    """Repeat Bruno's berm route, visiting Start between dumps."""

    cycle_limit = 3
    end_state = RunEnd
    success_outcomes = frozenset({Outcome.EARLY_DUMP_SUCCESS})
    transitions = {
        (EnableBermObstacle, Outcome.BERM_OBSTACLE_ENABLED): Excavate,
        (Excavate, Outcome.EXCAVATE_SUCCESS): RaiseArmsFully,
        (RaiseArmsFully, Outcome.ARMS_FULLY_RAISED): TraverseToConstruction,
        (TraverseToConstruction, Outcome.CONSTRUCTION_REACHED): AlignToBerm,
        (AlignToBerm, Outcome.SPIN_SUCCESS): DisableBermObstacle,
        (DisableBermObstacle, Outcome.BERM_OBSTACLE_DISABLED): BrunoEnterBerm,
        (BrunoEnterBerm, Outcome.BERM_REACHED): BrunoEarlyDump,
        (BrunoEarlyDump, Outcome.EARLY_DUMP_SUCCESS): BrunoExitBerm,
        (BrunoExitBerm, Outcome.BERM_EXITED): 'RestoreBermObstacle',
        ('RestoreBermObstacle', Outcome.BERM_OBSTACLE_ENABLED): BrunoTraverseToExcavation,
        (BrunoTraverseToExcavation, Outcome.EXCAVATION_REACHED): TraverseToStart,
        (TraverseToStart, Outcome.START_REACHED): 'ReturnToExcavation',
        ('ReturnToExcavation', Outcome.EXCAVATION_REACHED): Excavate,
    }

    @classmethod
    def valid(cls, request, arena_markers=None):
        if (request.routine_index != Dig.Goal.BRUNO_INDEX
                or berm_approach(arena_markers) is None):
            return False
        start = arena_markers.start_goal()
        excavation = arena_markers.excavation_goal()
        return (start is not None and excavation is not None
                and start.header.frame_id == excavation.header.frame_id)

    @classmethod
    def build_states(cls, request, arena_markers):
        approach = berm_approach(arena_markers, TraverseToConstruction.tolerance.y)
        if approach is None:
            raise ValueError('Missing berm approach')
        staging, _, entry_limit, exit_limit = approach
        excavation = BrunoTraverseToExcavation(arena_markers.excavation_goal)

        def start_with_excavation_heading():
            target = arena_markers.start_goal()
            heading = excavation.goal_provider()
            if (target is None or heading is None
                    or target.header.frame_id != heading.header.frame_id):
                return None
            goal = deepcopy(target)
            goal.pose.orientation = deepcopy(heading.pose.orientation)
            return goal

        return {
            Excavate: Excavate(request.routine_index),
            RaiseArmsFully: RaiseArmsFully(),
            TraverseToConstruction: TraverseToConstruction(lambda: staging),
            AlignToBerm: AlignToBerm(arena_markers.berm_goal),
            BrunoEnterBerm: BrunoEnterBerm(staging, entry_limit),
            BrunoEarlyDump: BrunoEarlyDump(arena_markers.berm_goal),
            BrunoExitBerm: BrunoExitBerm(staging, exit_limit),
            BrunoTraverseToExcavation: excavation,
            TraverseToStart: TraverseToStart(start_with_excavation_heading),
            'ReturnToExcavation': excavation,
            RunEnd: RunEnd(),
        }

    @classmethod
    def from_goal(cls, request, arena_markers=None, *, berm_obstacle_client):
        machine = super().from_goal(request, arena_markers, berm_obstacle_client=berm_obstacle_client)
        machine.states['RestoreBermObstacle'] = machine.states[EnableBermObstacle]
        # Fill each state's failure transitions from its declared outcomes.
        machine.transitions = {
            (name, outcome): cls.transitions.get((name, outcome), RunEnd)
            for name, state in machine.states.items() if name is not RunEnd
            for outcome in state.outcomes
        }
        return machine

    def advance(self, outcome):
        dumped = (not self.done and self.current is BrunoEarlyDump
                  and outcome is Outcome.EARLY_DUMP_SUCCESS)
        if dumped and self.completed_cycles + 1 == self.cycle_limit:
            self.transitions[BrunoEarlyDump, outcome] = RunEnd
        super().advance(outcome)
        if dumped:
            self.completed_cycles += 1
