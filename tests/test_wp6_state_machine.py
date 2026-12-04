"""State transitions with simulated sensor and planner observations."""

import math
import unittest

from parking_system.wp2_space_assessment import Bay, Decision
from parking_system.wp6_control.state_machine import (
    Action, Config, ExecutionFeedback, Observation, ParkingStateMachine, PlanResult, State,
)


def bay(number=1, decision=Decision.ACCEPT):
    return Bay((1., 0., 0.), 1, (2., 2., math.pi/2), decision=decision, id=number)


def frame(now, **values):
    args = dict(now=now, pose=(0., 0., 0.), speed=0., pose_stamp=now,
                map_stamp=now, safety_stamp=now, safety_clear=True,
                assessment_stamp=now, bays=(bay(),))
    args.update(values)
    return Observation(**args)


def planning():
    machine = ParkingStateMachine()
    machine.step(frame(0.))
    machine.step(frame(.1))
    command = machine.step(frame(2.4))
    assert command.action == Action.REQUEST_PLAN
    return machine


def executing():
    machine = planning()
    result = PlanResult(1, 1, True, plan=("checked path",), map_stamp=2.4)
    assert machine.step(frame(2.5, plan_result=result)).action == Action.EXECUTE
    return machine


class StateMachineTests(unittest.TestCase):
    def test_each_reject_decision_is_skipped(self):
        for decision in Decision:
            if decision.is_reject or decision == Decision.PENDING:
                with self.subTest(decision=decision):
                    machine = ParkingStateMachine()
                    self.assertEqual(machine.step(frame(0., bays=(bay(decision=decision),))).action,
                                     Action.SEARCH)

    def test_unobserved_candidate_is_held_for_observation(self):
        machine = ParkingStateMachine()
        result = machine.step(frame(0., bays=(bay(decision=Decision.PENDING_UNOBSERVED),)))
        self.assertEqual(result.action, Action.HOLD)

    def test_must_stop_and_wait_for_observation_interval(self):
        machine = ParkingStateMachine()
        self.assertEqual(machine.step(frame(0., speed=.2)).action, Action.HOLD)
        machine.step(frame(.1, speed=.2))
        machine.step(frame(.2))
        self.assertEqual(machine.step(frame(1.)).action, Action.HOLD)
        self.assertEqual(machine.step(frame(2.5)).action, Action.REQUEST_PLAN)

    def test_cached_accept_is_not_a_fresh_assessment(self):
        machine = ParkingStateMachine()
        machine.step(frame(0.))
        machine.step(frame(.1))
        self.assertEqual(machine.step(frame(2.5, assessment_stamp=None)).action, Action.HOLD)
        self.assertEqual(machine.step(frame(2.6, assessment_stamp=.05)).action, Action.HOLD)
        self.assertEqual(machine.step(frame(8.2)).reason, "assessment_timeout")

    def test_changed_bay_is_rejected_before_requesting_plan(self):
        machine = ParkingStateMachine()
        machine.step(frame(0.))
        machine.step(frame(.1))
        result = machine.step(frame(2.4, bays=(bay(decision=Decision.REJECT_OBSTRUCTED),)))
        self.assertEqual(result.reason, "bay_not_accepted_after_stop")
        self.assertEqual(machine.step(frame(2.5)).action, Action.SEARCH)

    def test_acceptance_is_not_permission_to_drive_without_a_checked_plan(self):
        machine = planning()
        self.assertEqual(machine.step(frame(2.5)).action, Action.HOLD)
        bad = PlanResult(1, 1, False, plan=(1,), map_stamp=2.4)
        self.assertEqual(machine.step(frame(2.6, plan_result=bad)).action, Action.HOLD)
        self.assertEqual(machine.state, State.SEARCHING)

    def test_mismatched_and_old_map_plans_are_not_executed(self):
        for result in (PlanResult(3, 1, True, (1,), 2.4),
                       PlanResult(1, 4, True, (1,), 2.4),
                       PlanResult(1, 1, True, (1,), 1.0)):
            machine = planning()
            self.assertEqual(machine.step(frame(2.5, plan_result=result)).action, Action.HOLD)

    def test_planning_timeout(self):
        machine = planning()
        self.assertEqual(machine.step(frame(10.5)).reason, "planning_timeout")

    def test_movement_during_planning_requires_another_stop(self):
        machine = planning()
        result = machine.step(frame(2.5, speed=.1))
        self.assertEqual(result.cancel_request_id, 1)
        self.assertEqual(machine.state, State.STOPPING)

    def test_obstacle_cancels_path_and_requires_new_assessment(self):
        machine = executing()
        result = machine.step(frame(2.6, safety_clear=False))
        self.assertEqual(result.action, Action.HOLD)
        self.assertEqual(result.cancel_request_id, 1)
        self.assertEqual(machine.state, State.BLOCKED)
        self.assertEqual(machine.step(frame(3.)).action, Action.HOLD)
        self.assertNotEqual(machine.state, State.EXECUTING)

    def test_persistent_obstacle_defers_bay_without_permanent_static_rejection(self):
        machine = executing()
        machine.step(frame(2.6, safety_clear=False))
        machine.step(frame(10., safety_clear=False))
        self.assertIsNone(machine.bay)
        self.assertEqual(machine.step(frame(10.1)).action, Action.SEARCH)
        self.assertEqual(machine.step(frame(26.)).action, Action.HOLD)

    def test_stale_data_holds_and_invalidates_execution(self):
        for key in ("pose_stamp", "map_stamp", "safety_stamp"):
            machine = executing()
            result = machine.step(frame(3., **{key:2.}))
            self.assertEqual(result.action, Action.HOLD)
            self.assertEqual(result.cancel_request_id, 1)
            self.assertIsNone(machine.plan)

    def test_emergency_stop_is_latched(self):
        machine = executing()
        self.assertEqual(machine.step(frame(3., emergency_stop=True)).action, Action.HOLD)
        self.assertEqual(machine.state, State.FAILED)
        self.assertEqual(machine.step(frame(4.)).action, Action.HOLD)

    def test_clock_reset_and_nonfinite_pose_fail_closed(self):
        machine = planning()
        self.assertEqual(machine.step(frame(1.)).action, Action.HOLD)
        self.assertEqual(machine.state, State.FAILED)
        machine = ParkingStateMachine()
        machine.step(frame(1., pose=(math.nan, 0., 0.)))
        self.assertEqual(machine.state, State.FAILED)

    def test_old_completion_cannot_mark_new_request_parked(self):
        machine = executing()
        command = machine.step(frame(2.6, execution=ExecutionFeedback(42, "complete")))
        self.assertEqual(command.action, Action.EXECUTE)

    def test_success_requires_goal_pose_and_continuous_standstill(self):
        machine = executing()
        machine.step(frame(2.6, execution=ExecutionFeedback(1, "complete")))
        goal = machine.bay.goal
        machine.step(frame(2.7, pose=goal))
        machine.step(frame(3., pose=goal, speed=.1))
        machine.step(frame(3.1, pose=goal))
        self.assertEqual(machine.step(frame(4., pose=goal)).action, Action.HOLD)
        self.assertEqual(machine.step(frame(4.7, pose=goal)).action, Action.FINISHED)
        self.assertEqual(machine.state, State.PARKED)

    def test_completion_outside_goal_is_not_success(self):
        machine = executing()
        machine.step(frame(2.6, execution=ExecutionFeedback(1, "complete")))
        self.assertEqual(machine.step(frame(2.7)).reason, "final_pose_outside_tolerance")

    def test_events_record_bay_and_transition_reason(self):
        machine = planning()
        self.assertEqual(machine.events[-1]['bay_id'], 1)
        self.assertEqual(machine.events[-1]['state'], 'planning')

    def test_invalid_configuration_is_rejected(self):
        with self.assertRaises(ValueError):
            Config(observation_s=-1.)

    def test_missing_execution_or_verification_progress_times_out(self):
        machine = executing()
        self.assertEqual(machine.step(frame(123.)).reason, "execution_timeout")
        machine = executing()
        machine.step(frame(2.6, execution=ExecutionFeedback(1, "complete")))
        self.assertEqual(machine.step(frame(11., pose=machine.bay.goal)).reason, "verification_timeout")

    def test_nonfinite_bay_goal_is_not_sent_to_planner(self):
        machine = ParkingStateMachine()
        invalid = bay()
        invalid.goal = (math.nan, 2., 0.)
        self.assertEqual(machine.step(frame(0., bays=(invalid,))).action, Action.SEARCH)


if __name__ == '__main__':
    unittest.main()
