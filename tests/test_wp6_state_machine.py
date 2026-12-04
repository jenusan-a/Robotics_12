"""State transitions using a small test configuration rather than production timings."""

from dataclasses import replace
import math
import unittest

from parking_system.wp2_space_assessment import Bay, Decision
from parking_system.wp6_control.state_machine import (
    Action, Config, ExecutionFeedback, Observation, ParkingStateMachine, PlanResult, State,
)

TEST_CONFIG = Config(stop_speed=.02, observation_s=.6, assessment_timeout_s=4.,
                     plan_timeout_s=2., blocked_timeout_s=1.2, execution_timeout_s=5.,
                     verification_timeout_s=2.5, retry_s=2., reassessment_retry_s=.8,
                     reassessment_retries=2, max_age_s=.15, verify_s=.4,
                     position_tolerance_m=.1, heading_tolerance_rad=.05)
STEP = TEST_CONFIG.max_age_s/3


def bay(number=1, decision=Decision.ACCEPT):
    return Bay((1., 0., 0.), 1, (2., 2., math.pi/2), decision=decision, id=number)


def frame(now, **values):
    args = dict(now=now, pose=(0., 0., 0.), speed=0., pose_stamp=now,
                map_stamp=now, safety_stamp=now, safety_clear=True,
                assessment_stamp=now, bays=(bay(),))
    args.update(values)
    return Observation(**args)


def planning(config=TEST_CONFIG):
    machine = ParkingStateMachine(config)
    machine.step(frame(0.))
    machine.step(frame(STEP))
    command = machine.step(frame(STEP+config.observation_s+STEP))
    assert command.action == Action.REQUEST_PLAN
    return machine


def executing(config=TEST_CONFIG):
    machine = planning(config)
    result = PlanResult(machine.request_id, machine.bay.id, True,
                        plan=("checked path",), map_stamp=machine.request_map_stamp)
    assert machine.step(frame(machine.last_time+STEP, plan_result=result)).action == Action.EXECUTE
    return machine


class StateMachineTests(unittest.TestCase):
    def test_rejected_and_unobserved_bays_have_different_actions(self):
        for decision in Decision:
            machine = ParkingStateMachine(TEST_CONFIG)
            result = machine.step(frame(0., bays=(bay(decision=decision),)))
            expected = Action.HOLD if decision in (Decision.ACCEPT, Decision.PENDING_UNOBSERVED) else Action.SEARCH
            with self.subTest(decision=decision):
                self.assertEqual(result.action, expected)

    def test_stop_and_observation_follow_the_supplied_config(self):
        for cfg in (TEST_CONFIG, replace(TEST_CONFIG, observation_s=TEST_CONFIG.observation_s*2)):
            machine = ParkingStateMachine(cfg)
            machine.step(frame(0., speed=cfg.stop_speed*2))
            machine.step(frame(STEP, speed=cfg.stop_speed*2))
            stopped = STEP*2
            machine.step(frame(stopped))
            self.assertEqual(machine.step(frame(stopped+cfg.observation_s-STEP)).action, Action.HOLD)
            self.assertEqual(machine.step(frame(stopped+cfg.observation_s+STEP)).action, Action.REQUEST_PLAN)

    def test_cached_accept_needs_fresh_assessment_and_has_a_timeout(self):
        machine = ParkingStateMachine(TEST_CONFIG)
        machine.step(frame(0.))
        machine.step(frame(STEP))
        now = STEP+TEST_CONFIG.observation_s+STEP
        self.assertEqual(machine.step(frame(now, assessment_stamp=None)).action, Action.HOLD)
        self.assertEqual(machine.step(frame(now+STEP, assessment_stamp=0.)).action, Action.HOLD)
        self.assertEqual(machine.step(frame(STEP+TEST_CONFIG.assessment_timeout_s+STEP)).reason,
                         "assessment_timeout")

    def test_previously_accepted_bay_recovers_after_temporary_obstruction(self):
        machine = ParkingStateMachine(TEST_CONFIG)
        machine.step(frame(0.))
        machine.step(frame(STEP))
        now = STEP+TEST_CONFIG.observation_s+STEP
        rejected = (bay(decision=Decision.REJECT_FINAL_POSE),)
        self.assertEqual(machine.step(frame(now, bays=rejected)).action, Action.HOLD)
        self.assertEqual(machine.state, State.RETRYING)
        self.assertEqual(machine.step(frame(machine.retry_until-STEP)).action, Action.HOLD)
        self.assertEqual(machine.step(frame(machine.retry_until+STEP)).action, Action.REQUEST_PLAN)
        self.assertNotIn(1, machine.rejected_ids)

    def test_second_failed_retry_rejects_bay_even_after_cooldown(self):
        machine = ParkingStateMachine(TEST_CONFIG)
        machine.step(frame(0.))
        machine.step(frame(STEP))
        rejected = (bay(decision=Decision.REJECT_FINAL_POSE),)
        machine.step(frame(STEP+TEST_CONFIG.observation_s+STEP, bays=rejected))
        for attempt in range(1, TEST_CONFIG.reassessment_retries+1):
            self.assertEqual(machine.reassessment_attempts[1], attempt)
            result = machine.step(frame(machine.retry_until+STEP, bays=rejected))
        self.assertEqual(result.reason, "reassessment_retries_exhausted")
        self.assertIn(1, machine.rejected_ids)
        self.assertEqual(machine.step(frame(machine.last_time+TEST_CONFIG.retry_s+STEP)).action, Action.SEARCH)

    def test_unobserved_bay_is_not_given_a_previously_accepted_retry(self):
        machine = ParkingStateMachine(TEST_CONFIG)
        pending = (bay(decision=Decision.PENDING_UNOBSERVED),)
        machine.step(frame(0., bays=pending))
        machine.step(frame(STEP, bays=pending))
        result = machine.step(frame(STEP+TEST_CONFIG.observation_s+STEP,
                                    bays=(bay(decision=Decision.REJECT_OBSTRUCTED),)))
        self.assertEqual(result.reason, "bay_not_accepted_after_stop")
        self.assertFalse(machine.reassessment_attempts)

    def test_missing_unsafe_mismatched_and_old_plans_cannot_execute(self):
        for kind in ('missing', 'unsafe', 'request', 'bay', 'map'):
            machine = planning()
            result = None if kind == 'missing' else PlanResult(
                machine.request_id+(kind == 'request'), machine.bay.id+(kind == 'bay'),
                kind != 'unsafe', ("path",), machine.request_map_stamp-(kind == 'map'))
            with self.subTest(kind=kind):
                self.assertEqual(machine.step(frame(machine.last_time+STEP, plan_result=result)).action, Action.HOLD)

    def test_planning_movement_cancels_the_request(self):
        machine = planning()
        result = machine.step(frame(machine.last_time+STEP, speed=TEST_CONFIG.stop_speed*2))
        self.assertEqual(result.cancel_request_id, machine.request_id)
        self.assertEqual(machine.state, State.STOPPING)

    def test_planning_execution_and_verification_timeouts(self):
        cases = [('planning_timeout', planning, TEST_CONFIG.plan_timeout_s),
                 ('execution_timeout', executing, TEST_CONFIG.execution_timeout_s)]
        for reason, setup, duration in cases:
            machine = setup()
            self.assertEqual(machine.step(frame(machine.since+duration+STEP)).reason, reason)
        machine = executing()
        machine.step(frame(machine.last_time+STEP, execution=ExecutionFeedback(machine.request_id, 'complete')))
        self.assertEqual(machine.step(frame(machine.since+TEST_CONFIG.verification_timeout_s+STEP,
                                            pose=machine.bay.goal)).reason, 'verification_timeout')

    def test_obstacle_cancels_execution_and_clearance_requires_reassessment(self):
        machine = executing()
        now = machine.last_time+STEP
        result = machine.step(frame(now, safety_clear=False))
        self.assertEqual(result.cancel_request_id, machine.request_id)
        self.assertEqual(result.action, Action.HOLD)
        self.assertEqual(machine.state, State.BLOCKED)
        self.assertEqual(machine.step(frame(now+STEP)).action, Action.HOLD)
        self.assertNotEqual(machine.state, State.EXECUTING)

    def test_obstacle_timeout_defers_without_permanently_rejecting_geometry(self):
        machine = executing()
        blocked = machine.last_time+STEP
        machine.step(frame(blocked, safety_clear=False))
        after = blocked+TEST_CONFIG.blocked_timeout_s+STEP
        machine.step(frame(after, safety_clear=False))
        self.assertIsNone(machine.bay)
        self.assertEqual(machine.step(frame(after+STEP)).action, Action.SEARCH)
        self.assertEqual(machine.step(frame(after+TEST_CONFIG.retry_s+STEP)).action, Action.HOLD)

    def test_stale_pose_map_or_safety_stops_execution(self):
        for key in ('pose_stamp', 'map_stamp', 'safety_stamp'):
            machine = executing()
            now = machine.last_time+STEP
            result = machine.step(frame(now, **{key:now-TEST_CONFIG.max_age_s-STEP}))
            self.assertEqual(result.action, Action.HOLD)
            self.assertEqual(result.cancel_request_id, machine.request_id)
            self.assertIsNone(machine.plan)

    def test_emergency_clock_reset_and_nonfinite_pose_fail_closed(self):
        for kind in ('emergency', 'clock', 'pose'):
            machine = executing()
            now = machine.last_time-STEP if kind == 'clock' else machine.last_time+STEP
            values = {'emergency_stop':True} if kind == 'emergency' else {}
            if kind == 'pose':values['pose'] = (math.nan, 0., 0.)
            self.assertEqual(machine.step(frame(now, **values)).action, Action.HOLD)
            self.assertEqual(machine.state, State.FAILED)
            self.assertEqual(machine.step(frame(now+STEP)).action, Action.HOLD)

    def test_old_completion_is_ignored_but_failed_execution_is_cancelled(self):
        machine = executing()
        now = machine.last_time+STEP
        self.assertEqual(machine.step(frame(now, execution=ExecutionFeedback(machine.request_id+1, 'complete'))).action,
                         Action.EXECUTE)
        result = machine.step(frame(now+STEP, execution=ExecutionFeedback(machine.request_id, 'failed')))
        self.assertEqual(result.reason, 'execution_failed')
        self.assertEqual(result.cancel_request_id, machine.request_id)

    def test_success_requires_continuous_configured_standstill(self):
        machine = executing()
        machine.step(frame(machine.last_time+STEP, execution=ExecutionFeedback(machine.request_id, 'complete')))
        goal, now = machine.bay.goal, machine.last_time+STEP
        machine.step(frame(now, pose=goal))
        machine.step(frame(now+STEP, pose=goal, speed=TEST_CONFIG.stop_speed*2))
        stopped = now+STEP*2
        machine.step(frame(stopped, pose=goal))
        self.assertEqual(machine.step(frame(stopped+TEST_CONFIG.verify_s-STEP, pose=goal)).action, Action.HOLD)
        self.assertEqual(machine.step(frame(stopped+TEST_CONFIG.verify_s+STEP, pose=goal)).action, Action.FINISHED)

    def test_final_position_and_heading_are_verified_separately(self):
        for kind in ('position', 'heading'):
            machine = executing()
            machine.step(frame(machine.last_time+STEP, execution=ExecutionFeedback(machine.request_id, 'complete')))
            x,y,yaw = machine.bay.goal
            pose = (x+TEST_CONFIG.position_tolerance_m*2,y,yaw) if kind == 'position' else (
                x,y,yaw+TEST_CONFIG.heading_tolerance_rad*2)
            self.assertEqual(machine.step(frame(machine.last_time+STEP, pose=pose)).reason,
                             'final_pose_outside_tolerance')

    def test_nonfinite_target_is_not_planned(self):
        invalid = bay()
        invalid.goal = (math.nan, 2., 0.)
        self.assertEqual(ParkingStateMachine(TEST_CONFIG).step(frame(0., bays=(invalid,))).action, Action.SEARCH)

    def test_accept_seen_during_observation_is_remembered_for_retry(self):
        machine = ParkingStateMachine(TEST_CONFIG)
        machine.step(frame(0., bays=(bay(decision=Decision.PENDING_UNOBSERVED),)))
        machine.step(frame(STEP))
        machine.step(frame(STEP*2))
        result = machine.step(frame(STEP+TEST_CONFIG.observation_s+STEP,
                                    bays=(bay(decision=Decision.REJECT_FINAL_POSE),)))
        self.assertEqual(result.reason, 'waiting_to_reassess')
        self.assertEqual(machine.state, State.RETRYING)

    def test_delayed_matching_plan_needs_a_recent_safety_map(self):
        machine = planning()
        checked = machine.request_map_stamp
        result = PlanResult(machine.request_id, machine.bay.id, True, ('path',), checked)
        command = machine.step(frame(checked+TEST_CONFIG.max_age_s+STEP, plan_result=result))
        self.assertEqual(command.action, Action.HOLD)
        self.assertIsNone(machine.plan)

    def test_missing_pose_or_timestamp_returns_hold_instead_of_raising(self):
        for values in ({'pose':None}, {'pose_stamp':None}, {'pose':('bad',0.,0.)}):
            machine = ParkingStateMachine(TEST_CONFIG)
            self.assertEqual(machine.step(frame(0., **values)).action, Action.HOLD)
            self.assertEqual(machine.state, State.FAILED)

    def test_nonboolean_safety_and_plan_flags_do_not_authorize_motion(self):
        machine = executing()
        self.assertEqual(machine.step(frame(machine.last_time+STEP, safety_clear='False')).action, Action.HOLD)
        machine = planning()
        result = PlanResult(machine.request_id, machine.bay.id, 'False', ('path',), machine.request_map_stamp)
        self.assertEqual(machine.step(frame(machine.last_time+STEP, plan_result=result)).action, Action.HOLD)


if __name__ == '__main__':
    unittest.main()
