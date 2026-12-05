import unittest

from parking_system.common.geometry import Point
from parking_system.wp6_control.state_machine import Action, State, Supervisor


class SupervisorTests(unittest.TestCase):
    def setUp(self):
        self.supervisor = Supervisor(None, {"obstacle_wait_s": 7.0})

    def test_readiness_pause_is_excluded_from_progress_timeout(self):
        pose = Point(0, 0, 0, 0)
        self.supervisor.retreat(pose, [(1, [pose, Point(1, 0, 0, 0)])], 1.0)
        self.supervisor.pause_tracking(2.0)
        self.supervisor.pause_tracking(5.0)
        self.supervisor.resume_tracking(10.0)
        self.assertEqual(self.supervisor.last_motion, 9.0)
        self.assertIsNone(self.supervisor.stall_reason(10.0, "motion_clear", exploration=True, kind="survey"))
        self.assertEqual(self.supervisor.stall_reason(12.0, "motion_clear", exploration=True, kind="survey"),
                         "no_progress")
        self.assertIsNone(
            self.supervisor.stall_reason(12.0, "commanded_stop", exploration=True, kind="survey"))

    def test_active_bay_verification_takes_priority_over_a_planner_timeout(self):
        self.supervisor.state = State.VERIFYING_PARK
        kwargs = {"confirmation_pending": False, "plan_requested_at": 1.0, "next_choice": 0.5}
        self.assertEqual(self.supervisor.next_action(10.0, 0.0, **kwargs), Action.VERIFY)
        self.supervisor.state = State.CHOOSING
        self.assertEqual(self.supervisor.next_action(10.0, 0.0, **kwargs), Action.PLAN_TIMEOUT)
        self.assertEqual(self.supervisor.next_action(9.0, 0.0, **kwargs), Action.WAIT)
