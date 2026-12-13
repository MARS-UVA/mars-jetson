"""One cycle includes the return traversal and requires its arena destination."""

from types import SimpleNamespace
from unittest.mock import Mock

from autonomy_msgs.action import Dig, Dump, ManageRobot
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from robot_super_intelligence.machines import MACHINES
from robot_super_intelligence.outcomes import Outcome


def arena(goal):
    return SimpleNamespace(construction_goal=lambda: PoseStamped(),
                           excavation_goal=lambda: goal)


def test_one_cycle_requires_excavation_approach():
    machine = MACHINES['one_cycle']
    request = ManageRobot.Goal(routine_index=0, time_limit_sec=120.0)
    assert not machine.valid(request, arena(None))
    assert machine.valid(request, arena(PoseStamped()))


def test_one_cycle_returns_after_dump_and_finishes_only_after_arrival():
    cls = MACHINES['one_cycle']
    markers = arena(PoseStamped())
    request = ManageRobot.Goal(routine_index=1, time_limit_sec=120.0)
    machine = cls.from_goal(request, markers)
    dispatch = Mock()
    for state, goal in (
        ('Excavate', Dig.Goal(index=1)),
        ('TraverseToConstruction', NavigateToPose.Goal(pose=markers.construction_goal())),
        ('DumpMaterial', Dump.Goal(index=1)),
    ):
        assert machine.state_name == state
        machine.state.start(dispatch, machine.advance)
        sent_goal, on_result = dispatch.call_args.args
        assert sent_goal == goal
        on_result('SUCCESS')
    assert machine.state_name == 'TraverseToExcavation'
    assert machine.result is None
    assert machine.completed_cycles == 1
    # Resolve the return destination when its action step starts.
    latest = PoseStamped()
    latest.pose.position.x = 2.5
    markers.excavation_goal = lambda: latest
    machine.state.start(dispatch, machine.advance)
    sent_goal, on_result = dispatch.call_args.args
    assert sent_goal == NavigateToPose.Goal(pose=latest)
    on_result('SUCCESS')
    assert machine.state_name == 'RunEnd'
    machine.advance(Outcome.RUN_END)
    assert machine.done
    assert machine.result is Outcome.EXCAVATION_REACHED


def test_one_cycle_has_transitions_for_all_declared_outcomes():
    cls = MACHINES['one_cycle']
    machine = cls.from_goal(ManageRobot.Goal(time_limit_sec=120.0), arena(PoseStamped()))
    for name, state in machine.states.items():
        if name != machine.end_state:
            for outcome in state.outcomes:
                assert (name, outcome) in machine.transitions
