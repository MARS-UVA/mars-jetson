"""Dig, traverse, dump, and return to the excavation approach once."""

from .dig_traverse_dump import DigTraverseDumpMachine
from ..machine import Machine
from ..outcomes import Outcome
from ..states import DumpMaterial, Excavate, RunEnd, TraverseToConstruction, TraverseToExcavation


class OneCycleMachine(Machine):
    state_types = (Excavate, TraverseToConstruction, DumpMaterial, TraverseToExcavation, RunEnd)
    initial_state = Excavate
    end_state = RunEnd
    success_outcomes = frozenset({Outcome.EXCAVATION_REACHED})
    transitions = {
        (Excavate, Outcome.EXCAVATE_SUCCESS): TraverseToConstruction,
        (TraverseToConstruction, Outcome.CONSTRUCTION_REACHED): DumpMaterial,
        (DumpMaterial, Outcome.DUMP_SUCCESS): TraverseToExcavation,
        (TraverseToExcavation, Outcome.EXCAVATION_REACHED): RunEnd,
        (Excavate, Outcome.FAILED): RunEnd,
        (TraverseToConstruction, Outcome.FAILED): RunEnd,
        (DumpMaterial, Outcome.FAILED): RunEnd,
        (TraverseToExcavation, Outcome.FAILED): RunEnd,
    }

    @classmethod
    def valid(cls, request, arena_markers=None):
        return (DigTraverseDumpMachine.valid(request, arena_markers)
                and arena_markers.excavation_goal() is not None)

    @classmethod
    def from_goal(cls, request, arena_markers=None):
        return cls(request.time_limit_sec, states={
            Excavate: Excavate(routine_index=request.routine_index),
            TraverseToConstruction: TraverseToConstruction(arena_markers.construction_goal),
            DumpMaterial: DumpMaterial(routine_index=request.routine_index),
            TraverseToExcavation: TraverseToExcavation(arena_markers.excavation_goal),
            RunEnd: RunEnd(),
        })

    def advance(self, outcome):
        previous = self.current
        super().advance(outcome)
        if previous is DumpMaterial and outcome is Outcome.DUMP_SUCCESS:
            self.completed_cycles += 1
