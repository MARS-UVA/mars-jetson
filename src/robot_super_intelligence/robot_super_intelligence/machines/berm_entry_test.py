"""Stage at the berm, drive in, dump, and reverse back to staging."""

from ..machine import Machine
from ..outcomes import Outcome
from ..states import BrunoEarlyDump, RunEnd, TraverseToConstruction
from ..states.bruno_berm import BrunoEnterBerm, BrunoExitBerm, berm_approach


class BermEntryTestMachine(Machine):
    initial_state = 'TraverseToBermStaging'
    end_state = 'RunEnd'
    success_outcomes = frozenset({Outcome.BERM_EXITED})
    transitions = {
        ('TraverseToBermStaging', Outcome.CONSTRUCTION_REACHED): 'BrunoEnterBerm',
        **{('TraverseToBermStaging', outcome): 'RunEnd'
           for outcome in TraverseToConstruction.outcomes - {Outcome.CONSTRUCTION_REACHED}},
        ('BrunoEnterBerm', Outcome.BERM_REACHED): 'BrunoEarlyDump',
        ('BrunoEnterBerm', Outcome.FAILED): 'RunEnd',
        ('BrunoEarlyDump', Outcome.EARLY_DUMP_SUCCESS): 'BrunoExitBerm',
        **{('BrunoEarlyDump', outcome): 'RunEnd'
           for outcome in BrunoEarlyDump.outcomes - {Outcome.EARLY_DUMP_SUCCESS}},
        ('BrunoExitBerm', Outcome.BERM_EXITED): 'RunEnd',
        ('BrunoExitBerm', Outcome.FAILED): 'RunEnd',
    }

    @classmethod
    def valid(cls, request, arena_markers=None):
        return berm_approach(arena_markers) is not None

    @classmethod
    def from_goal(cls, request, arena_markers=None):
        approach = berm_approach(arena_markers, TraverseToConstruction.aligned_tolerance.y)
        if approach is None:
            raise ValueError('Berm entry requires valid construction and berm markers')
        staging, berm, entry_limit, exit_limit = approach
        return cls(request.time_limit_sec, states={
            'TraverseToBermStaging': TraverseToConstruction(lambda: staging, require_heading=True),
            'BrunoEnterBerm': BrunoEnterBerm(staging, entry_limit),
            'BrunoEarlyDump': BrunoEarlyDump(lambda: berm),
            'BrunoExitBerm': BrunoExitBerm(staging, exit_limit),
            'RunEnd': RunEnd(),
        })
