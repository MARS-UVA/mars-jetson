"""Dig once, align at construction, dump, and return orange-end first."""

from autonomy_msgs.action import Dig

from .berm_machine import BermMachine
from ..states.bruno_berm import BrunoEnterBerm, BrunoExitBerm, berm_approach
from ..outcomes import Outcome
from ..states import (
    AlignToBerm, BrunoTraverseToExcavation, BrunoEarlyDump, Excavate, RunEnd,
    DisableBermObstacle, EnableBermObstacle, RaiseArmsFully, TraverseToConstruction,
)


class BrunoOneCycle(BermMachine):
    state_types = (EnableBermObstacle, Excavate, RaiseArmsFully, TraverseToConstruction, AlignToBerm,
                   DisableBermObstacle, BrunoEnterBerm, BrunoEarlyDump, BrunoExitBerm,
                   BrunoTraverseToExcavation, RunEnd)
    end_state = RunEnd
    success_outcomes = frozenset({Outcome.EXCAVATION_REACHED})
    transitions = {
        (EnableBermObstacle, Outcome.BERM_OBSTACLE_ENABLED): Excavate,
        (EnableBermObstacle, Outcome.FAILED): RunEnd,
        (Excavate, Outcome.EXCAVATE_SUCCESS): RaiseArmsFully,
        (RaiseArmsFully, Outcome.ARMS_FULLY_RAISED): TraverseToConstruction,
        (RaiseArmsFully, Outcome.FAILED): RunEnd,
        (TraverseToConstruction, Outcome.CONSTRUCTION_REACHED): AlignToBerm,
        (AlignToBerm, Outcome.SPIN_SUCCESS): DisableBermObstacle,
        (DisableBermObstacle, Outcome.BERM_OBSTACLE_DISABLED): BrunoEnterBerm,
        (DisableBermObstacle, Outcome.FAILED): RunEnd,
        (BrunoEnterBerm, Outcome.BERM_REACHED): BrunoEarlyDump,
        (BrunoEarlyDump, Outcome.EARLY_DUMP_SUCCESS): BrunoExitBerm,
        (BrunoExitBerm, Outcome.BERM_EXITED): 'RestoreBermObstacle',
        ('RestoreBermObstacle', Outcome.BERM_OBSTACLE_ENABLED): BrunoTraverseToExcavation,
        ('RestoreBermObstacle', Outcome.FAILED): RunEnd,
        (Excavate, Outcome.FAILED): RunEnd,
        (AlignToBerm, Outcome.FAILED): RunEnd,
        (BrunoEnterBerm, Outcome.FAILED): RunEnd,
        (BrunoEarlyDump, Outcome.FAILED): RunEnd,
        (BrunoEarlyDump, Outcome.POSSIBLY_BEACHED): RunEnd,
        (BrunoExitBerm, Outcome.FAILED): RunEnd,
        **{(TraverseToConstruction, outcome): RunEnd
           for outcome in TraverseToConstruction.outcomes - {Outcome.CONSTRUCTION_REACHED}},
        **{(BrunoTraverseToExcavation, outcome): RunEnd
           for outcome in BrunoTraverseToExcavation.outcomes},
    }

    @classmethod
    def valid(cls, request, arena_markers=None):
        return (request.routine_index == Dig.Goal.BRUNO_INDEX
                and berm_approach(arena_markers) is not None
                and arena_markers.excavation_goal() is not None)

    @classmethod
    def build_states(cls, request, arena_markers):
        approach = berm_approach(arena_markers, TraverseToConstruction.tolerance.y)
        if approach is None:
            raise ValueError('Missing berm approach')
        staging, _, entry_limit, exit_limit = approach
        return {
            Excavate: Excavate(request.routine_index),
            RaiseArmsFully: RaiseArmsFully(),
            TraverseToConstruction: TraverseToConstruction(lambda: staging),
            AlignToBerm: AlignToBerm(arena_markers.berm_goal),
            BrunoEnterBerm: BrunoEnterBerm(staging, entry_limit),
            BrunoEarlyDump: BrunoEarlyDump(arena_markers.berm_goal),
            BrunoExitBerm: BrunoExitBerm(staging, exit_limit),
            BrunoTraverseToExcavation: BrunoTraverseToExcavation(arena_markers.excavation_goal),
            RunEnd: RunEnd(),
        }

    @classmethod
    def from_goal(cls, request, arena_markers=None, *, berm_obstacle_client):
        machine = super().from_goal(request, arena_markers, berm_obstacle_client=berm_obstacle_client)
        # The same state has a different successor on the return leg.
        machine.states['RestoreBermObstacle'] = machine.states[EnableBermObstacle]
        return machine

    def advance(self, outcome):
        previous = self.current
        super().advance(outcome)
        if previous is BrunoEarlyDump and outcome is Outcome.EARLY_DUMP_SUCCESS:
            self.completed_cycles += 1
