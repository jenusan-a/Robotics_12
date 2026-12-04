"""Check cache handoff and stop-time reassessment without ROS dependencies."""

import unittest
from unittest.mock import patch
import json
from pathlib import Path

from parking_system.common.geometry import Vehicle
from parking_system.common.obstacle_map import ObstacleMap
from parking_system.wp2_space_assessment import Bay, Decision
from parking_system.wp6_control import Action, BayObserver, ParkingStateMachine, step_with_map
from test_wp6_state_machine import frame
from synthetic_lot import lot_map

MODULE = 'parking_system.wp6_control.bay_observer'


class BayObserverTests(unittest.TestCase):
    @patch(MODULE+'.find_bays')
    def test_emergency_and_stale_observations_hold_without_touching_map(self, find):
        observer = BayObserver(object(), {})
        machine = ParkingStateMachine()
        command = step_with_map(machine, observer, frame(1., map_stamp=0.), None, 0.)
        self.assertEqual(command.action, Action.HOLD)
        command = step_with_map(machine, observer, frame(2., emergency_stop=True), None, 0.)
        self.assertEqual(command.action, Action.HOLD)
        find.assert_not_called()

    def test_real_wp2_wrapper_preserves_ids_on_synthetic_map(self):
        root = Path(__file__).resolve().parents[1]
        cfg = json.loads((root/'config/bay_assessment.json').read_text())
        grid = ObstacleMap(*lot_map())
        observer = BayObserver(Vehicle.load(), cfg)
        pose = (-4., -6.6467, 0.)
        first = observer.update(grid, pose, 0., 1.)
        second = observer.update(grid, pose, 0., 2.)
        self.assertTrue(first.bays)
        self.assertEqual([b.id for b in first.bays], [b.id for b in second.bays])
        self.assertTrue(all(isinstance(b.decision, Decision) for b in second.bays))

    @patch(MODULE+'.find_bays')
    def test_previous_bays_are_passed_back_once_per_new_map(self, find):
        candidate = Bay((1.,0.,0.), 1, (2.,2.,0.), Decision.ACCEPT, id=7)
        find.return_value = [candidate]
        observer = BayObserver(object(), {})
        first = observer.update(object(), (0,0,0), 0., 1.)
        observer.update(object(), (0,0,0), 0., 1.)
        self.assertEqual(find.call_count, 1)
        observer.update(object(), (0,0,0), 0., 2.)
        self.assertEqual(find.call_args.kwargs['known'][0].id, 7)
        first.bays[0].decision = Decision.REJECT_OBSTRUCTED
        self.assertEqual(observer.known[0].decision, Decision.ACCEPT)

    @patch(MODULE+'.assess')
    @patch(MODULE+'.find_bays')
    def test_selected_cached_accept_is_assessed_again(self, find, assess):
        find.return_value = [Bay((1.,0.,0.), 1, (2.,2.,0.), Decision.ACCEPT, id=7)]
        assess.side_effect = lambda grid, bay, *args: setattr(bay, 'decision', Decision.REJECT_FINAL_POSE)
        observer = BayObserver(object(), {})
        update = observer.update(object(), (0,0,0), 0., 2., selected_id=7)
        self.assertEqual(update.bays[0].decision, Decision.REJECT_FINAL_POSE)
        self.assertEqual(update.assessment_stamp, 2.)
        self.assertEqual(update.assessed_id, 7)

    @patch(MODULE+'.find_bays', return_value=[])
    def test_missing_bay_or_old_map_cannot_claim_fresh_assessment(self, find):
        observer = BayObserver(object(), {})
        self.assertIsNone(observer.update(object(), (0,0,0), 0., 2., 9).assessment_stamp)
        self.assertIsNone(observer.update(object(), (0,0,0), 0., 1., 9).assessment_stamp)
        self.assertEqual(find.call_count, 1)

    @patch(MODULE+'.assess')
    @patch(MODULE+'.find_bays')
    def test_state_machine_requests_path_only_after_selected_bay_reassessment(self, find, assess):
        candidate = Bay((1.,0.,0.), 1, (2.,2.,0.), Decision.ACCEPT, id=7)
        find.side_effect = lambda *args, **kwargs: list(kwargs['known']) or [candidate]
        observer = BayObserver(object(), {})
        machine = ParkingStateMachine()
        self.assertEqual(step_with_map(machine, observer, frame(0.), object(), 0.).action, Action.HOLD)
        step_with_map(machine, observer, frame(.1), object(), 0.)
        command = step_with_map(machine, observer, frame(2.4), object(), 0.)
        self.assertEqual(command.action, Action.REQUEST_PLAN)
        self.assertEqual(command.bay_id, 7)
        self.assertEqual(assess.call_count, 2)


if __name__ == '__main__':
    unittest.main()
