"""Dig once, align at construction, dump, and return orange-end first."""

from ..machine import Machine
from ..operations import DigOperation, DumpOperation
from ..outcomes import Outcome
from ..states import (
    AlignToBerm, BrunoTraverseToExcavation, DumpMaterial, Excavate, RunEnd,
    TraverseToConstruction,
)


class BrunoOneCycle(Machine):
    state_types = (Excavate, TraverseToConstruction, AlignToBerm, DumpMaterial,
                   BrunoTraverseToExcavation, RunEnd)
    initial_state = Excavate
    end_state = RunEnd
    success_outcomes = frozenset({Outcome.EXCAVATION_REACHED})
    transitions = {
        (Excavate, Outcome.EXCAVATE_SUCCESS): TraverseToConstruction,
        (TraverseToConstruction, Outcome.CONSTRUCTION_REACHED): AlignToBerm,
        (AlignToBerm, Outcome.SPIN_SUCCESS): DumpMaterial,
        (DumpMaterial, Outcome.DUMP_SUCCESS): BrunoTraverseToExcavation,
        (Excavate, Outcome.FAILED): RunEnd,
        (AlignToBerm, Outcome.FAILED): RunEnd,
        (DumpMaterial, Outcome.FAILED): RunEnd,
        **{(TraverseToConstruction, outcome): RunEnd
           for outcome in TraverseToConstruction.outcomes - {Outcome.CONSTRUCTION_REACHED}},
        **{(BrunoTraverseToExcavation, outcome): RunEnd
           for outcome in BrunoTraverseToExcavation.outcomes},
    }

    @classmethod
    def valid(cls, request, arena_markers=None):
        return (DigOperation(None).valid_request(request) and DumpOperation(None).valid_request(request)
                and arena_markers is not None and arena_markers.construction_goal() is not None
                and arena_markers.berm_goal() is not None
                and arena_markers.excavation_goal() is not None)

    @classmethod
    def from_goal(cls, request, arena_markers=None):
        return cls(request.time_limit_sec, states={
            Excavate: Excavate(request.routine_index),
            TraverseToConstruction: TraverseToConstruction(arena_markers.construction_goal),
            AlignToBerm: AlignToBerm(arena_markers.berm_goal),
            DumpMaterial: DumpMaterial(request.routine_index),
            BrunoTraverseToExcavation: BrunoTraverseToExcavation(arena_markers.excavation_goal),
            RunEnd: RunEnd(),
        })

    def advance(self, outcome):
        previous = self.current
        super().advance(outcome)
        if previous is DumpMaterial and outcome is Outcome.DUMP_SUCCESS:
            self.completed_cycles += 1
