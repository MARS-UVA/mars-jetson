"""Public operation action and machine lifecycle for the state-manager node."""

from dataclasses import dataclass, field
from functools import partial
import math
import time

import rclpy
from autonomy_msgs.action import ManageRobot
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from robot_control_msgs.msg import RobotState
from std_srvs.srv import SetBool

from .arena_markers import ArenaMarkers
from .child_operation import ChildOperation
from .control_routing import ControlRouting
from .operations import (
    DigOperation, DriveStraightOperation, DumpOperation, EmptyDrumsOperation, NavigationOperation,
    RaiseArmsOperation, RegionNavigationOperation, SpinOperation,
)
from .machine_runner import MachineRunner
from .machines import MACHINES
from .machines.berm_machine import BermMachine
from .outcomes import Outcome
from .states import EnableBermObstacle


@dataclass
class Run:
    goal: object
    started: float = field(default_factory=time.monotonic)
    reason: str = ''
    operation: object = None
    runner: object = None
    deadline: object = None
    starting: bool = True
    completing: bool = False
    finished: bool = False
    outcome: str = ''
    state: str = ''
    latest_outcome: str = ''
    completed_cycles: int = 0


class StateManager(Node):
    def __init__(self, **kwargs):
        super().__init__('robot_super_intelligence', **kwargs)
        self.busy = False
        self.run = None
        self.arena_markers = ArenaMarkers(self)
        self.berm_obstacle_client = self.create_client(SetBool, 'SetBermObstacle')
        self.control = ControlRouting(
            self, is_busy=lambda: self.busy,
            is_stopping=lambda: self.run is not None and bool(self.run.reason),
            stop_run=self.stop_run)
        self.operations = {
            ManageRobot.Goal.NAVIGATE: NavigationOperation(self),
            ManageRobot.Goal.DIG: DigOperation(self),
            ManageRobot.Goal.DUMP: DumpOperation(self),
        }
        self.operations_by_goal_type = {
            operation.goal_type: operation for operation in self.operations.values()
        }
        self.operations_by_goal_type[RegionNavigationOperation.goal_type] = RegionNavigationOperation(self)
        self.operations_by_goal_type[SpinOperation.goal_type] = SpinOperation(self)
        self.operations_by_goal_type[DriveStraightOperation.goal_type] = DriveStraightOperation(self)
        self.operations_by_goal_type[RaiseArmsOperation.goal_type] = RaiseArmsOperation(self)
        self.operations_by_goal_type[EmptyDrumsOperation.goal_type] = EmptyDrumsOperation(self)
        self.machines = dict(MACHINES)
        self.action_server = ActionServer(
            self, ManageRobot, 'manage_robot',
            goal_callback=self.on_goal, cancel_callback=self.on_cancel,
            handle_accepted_callback=self.on_accepted)

    def stop_run(self, reason):
        # Lock first. Cancellation acknowledgement is not a stopping mechanism.
        if reason in (Outcome.ESTOP.value, Outcome.SHUTDOWN.value):
            self.control.engage_stop()
        else:
            self.control.lock_outputs()
        run = self.run
        if run is None:
            return
        if not run.reason or reason in (Outcome.ESTOP.value, Outcome.SHUTDOWN.value):
            run.reason = reason
        try:
            if run.runner is not None:
                run.runner.stop(Outcome(run.reason))
        except Exception as error:
            self.get_logger().error(f'State cleanup failed: {error}')
        finally:
            run.operation.cancel(run.reason)
            self.queue_finish(run)

    def on_goal(self, request):
        if (self.busy or self.control.changing_mode or self.control.estopped
                or not math.isfinite(request.time_limit_sec) or request.time_limit_sec <= 0):
            return GoalResponse.REJECT
        state = self.operations.get(request.operation)
        if request.operation == ManageRobot.Goal.RUN_MACHINE:
            machine = self.machines.get(request.machine_name)
            if machine is None or not machine.valid(request, self.arena_markers):
                return GoalResponse.REJECT
        elif state is None or not state.valid_request(request):
            return GoalResponse.REJECT
        if not self.control.mux.service_is_ready():
            return GoalResponse.REJECT
        if state is not None and not state.client.server_is_ready():
            return GoalResponse.REJECT
        self.busy = True
        return GoalResponse.ACCEPT

    def on_cancel(self, goal):
        self.stop_run(Outcome.CANCELED.value)
        return CancelResponse.ACCEPT

    def feedback(self, run, state=None):
        if state is not None:
            run.state = state
        if run.runner is not None:
            machine = run.runner.machine
            run.state = machine.state_name
            run.latest_outcome = machine.latest_outcome
            run.completed_cycles = machine.completed_cycles
        run.goal.publish_feedback(ManageRobot.Feedback(
            state=run.state, latest_outcome=run.latest_outcome,
            completed_cycles=run.completed_cycles,
            elapsed_sec=float(time.monotonic() - run.started)))

    def dispatch(self, run, goal, on_complete, *, include_result=False):
        if self.run is run and not run.finished:
            run.operation.start(goal, on_complete, include_result=include_result)

    def on_accepted(self, goal):
        run = Run(goal)
        self.run = run
        run.operation = ChildOperation(
            self, self.control, self.operations_by_goal_type,
            on_feedback=lambda state: self.feedback(run, state),
            on_failure=self.stop_run,
            on_idle=lambda: self.queue_finish(run))
        if not goal.is_cancel_requested:
            goal.executing()
        def deadline():
            if run.deadline is not None:
                run.deadline.cancel()
            if self.run is run and not run.finished:
                self.stop_run(Outcome.TIME_LIMIT_REACHED.value)
        try:
            run.deadline = self.create_timer(
                goal.request.time_limit_sec, deadline, clock=self.control.steady_clock)
            if self.control.estopped:
                run.reason = Outcome.ESTOP.value
            if goal.is_cancel_requested:
                run.reason = Outcome.CANCELED.value
            if run.reason:
                run.starting = False
                self.stop_run(run.reason)
            elif goal.request.operation == ManageRobot.Goal.RUN_MACHINE:
                self.control.select('', lambda error: self.machine_selected(run, error))
            else:
                run.starting = False
                operation = self.operations[goal.request.operation]
                self.control.publish_mode(operation.mode)
                self.dispatch(run, operation.goal_from_request(goal.request),
                              lambda outcome: self.operation_completed(run, outcome))
        except Exception as error:
            run.starting = False
            self.get_logger().error(f'Cannot start operation: {error}')
            self.stop_run(Outcome.FAILED.value)

    def machine_selected(self, run, error):
        if self.run is not run or run.finished:
            return
        run.starting = False
        if error is not None:
            self.stop_run(Outcome.FAILED.value)
        elif run.reason:
            self.queue_finish(run)
        else:
            try:
                self.control.publish_mode(RobotState.FULL_AUTO)
                machine_type = self.machines[run.goal.request.machine_name]
                options = {}
                if issubclass(machine_type, BermMachine):
                    options['berm_obstacle_client'] = self.berm_obstacle_client
                machine = machine_type.from_goal(
                    run.goal.request, arena_markers=self.arena_markers, **options)
                run.runner = MachineRunner(
                    self, machine,
                    partial(self.dispatch, run),
                    lambda: self.feedback(run))
                run.runner.start(lambda outcome: self.machine_completed(run, outcome))
            except Exception as error:
                self.get_logger().error(f'Cannot start machine: {error}')
                self.stop_run(Outcome.FAILED.value)

    def operation_completed(self, run, outcome):
        if self.run is run and not run.finished:
            run.outcome = outcome
            self.queue_finish(run)

    def machine_completed(self, run, outcome):
        if self.run is not run or run.finished:
            return
        run.outcome = outcome.value
        if not run.reason:
            self.stop_run(outcome.value)
        else:
            self.queue_finish(run)

    def queue_finish(self, run):
        # In particular, finish cancellation after the cancel callback returns
        # and ROS has moved the parent goal into CANCELING.
        self.executor.create_task(self.maybe_finish, run)

    def maybe_finish(self, run):
        if (self.run is not run or run.finished or run.completing
                or run.starting or run.operation.active):
            return
        if not run.reason and not run.outcome:
            return
        run.completing = True
        if run.deadline is not None:
            run.deadline.cancel()
            self.destroy_timer(run.deadline)
            run.deadline = None
        self.control.lock_outputs()
        machine = run.runner.machine if run.runner is not None else None
        if isinstance(machine, BermMachine) and machine.restore_berm:
            self.restore_berm(run)
        else:
            self.restore_control(run)

    def restore_berm(self, run):
        # Cancellation bypasses normal transitions. Keep outputs locked while
        # restoring the mask, but bound cleanup even if simulation is paused.
        restore = EnableBermObstacle(self.berm_obstacle_client)

        def completed(outcome):
            nonlocal timer
            if timer is None:
                return
            self.destroy_timer(timer)
            timer = None
            if outcome is not Outcome.BERM_OBSTACLE_ENABLED:
                restore.cancel()
                self.get_logger().error('Could not confirm berm obstacle restoration')
                if (run.reason or run.outcome) in run.runner.machine.success_outcomes:
                    run.reason = Outcome.FAILED.value
            self.restore_control(run)

        timer = self.create_timer(
            2.0, lambda: completed(Outcome.FAILED), clock=self.control.steady_clock)
        restore.start(None, completed)

    def restore_control(self, run):
        if self.control.estopped:
            self.finish_run(run, None)
        else:
            self.control.select('teleop', lambda error: self.finish_run(run, error))

    def finish_run(self, run, error):
        if self.run is not run or run.finished:
            return
        if error is not None:
            if not self.control.estopped:
                self.get_logger().error(f'Cannot restore teleop: {error}')
                self.control.engage_stop()
                run.reason = Outcome.FAILED.value
        elif not self.control.estopped:
            self.control.publish_mode(RobotState.TELEOP)
        outcome = run.reason or run.outcome
        result = ManageRobot.Result(
            success=outcome == 'SUCCESS' or (
                run.runner is not None and outcome in run.runner.machine.success_outcomes),
            outcome=outcome, completed_cycles=run.completed_cycles)
        run.finished = True
        if run.goal.is_cancel_requested:
            result.success = False
            result.outcome = Outcome.CANCELED.value
            run.goal.canceled(result)
        elif result.success:
            run.goal.succeed(result)
        else:
            run.goal.abort(result)
        self.run = None
        self.busy = False

    def destroy_node(self):
        self.action_server.destroy()
        for state in self.operations_by_goal_type.values():
            state.client.destroy()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = StateManager()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.stop_run(Outcome.SHUTDOWN.value)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
