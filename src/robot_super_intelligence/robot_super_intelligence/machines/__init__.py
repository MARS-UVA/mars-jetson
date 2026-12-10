"""Runnable machine definitions sharing the same execution engine."""

from .full_auto import FullAutoMachine
from .run_start import RunStartMachine
from .dig_traverse_dump import DigTraverseDumpMachine
from .one_cycle import OneCycleMachine
from .start_berm_test import StartBermTestMachine
from .early_dump_test import EarlyDumpTestMachine
from .berm_entry_test import BermEntryTestMachine
from .spin_test import SpinTestClockwiseMachine, SpinTestMachine


MACHINES = {
    'full_auto': FullAutoMachine,
    'run_start': RunStartMachine,
    'dig_traverse_dump': DigTraverseDumpMachine,
    'one_cycle': OneCycleMachine,
    'start_berm_test': StartBermTestMachine,
    'early_dump_test': EarlyDumpTestMachine,
    'early_dump_test_direct': EarlyDumpTestMachine,
    'berm_entry_test': BermEntryTestMachine,
    'spin_test': SpinTestMachine,
    'spin_test_cw': SpinTestClockwiseMachine,
}
