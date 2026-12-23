import math
import sys
import unittest
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'rm_vision_manager'))
from rm_vision_manager.core import Candidate, Feedback, Manager, Observation, SEARCH, TRACKING, pixel_yaw


class ManagerTest(unittest.TestCase):
    def setUp(self):
        self.m = Manager(priorities={'1': 0, '2': 1}, stable_frames=2)

    def candidate(self, id='1', yaw=.2, stamp=1., camera='front'):
        return Candidate(id, yaw, stamp, camera)

    def step(self, now=1., candidates=None, obs=None, feedback=True):
        return self.m.step(now, candidates or [], Feedback(now, 0.) if feedback else None, obs)

    def acquire(self):
        c = self.step(candidates=[self.candidate()])
        for now in (1.01, 1.02):
            c = self.step(now, obs=Observation(now, c.token, '1', .2, True, True, now, 'target'))
        return c

    def test_pixel_mapping_and_wrap(self):
        self.assertAlmostEqual(pixel_yaw(0, 640, math.radians(115), 0), math.radians(57.5))
        self.assertAlmostEqual(pixel_yaw(640, 640, math.radians(115), 0, True), math.radians(57.5))
        self.assertAlmostEqual(pixel_yaw(320, 640, 2., math.pi), -math.pi)
        with self.assertRaises(ValueError): pixel_yaw(0, 0, 2., 0)

    def test_priority_then_shortest_turn(self):
        c = self.step(candidates=[self.candidate('2', .01), self.candidate('1', 1.)])
        self.assertEqual(c.id, '1')
        m = Manager()
        c = m.step(1., [self.candidate('2', -.1), self.candidate('1', 1.)], Feedback(1., 0.), None)
        self.assertEqual(c.id, '2')
        m = Manager()
        c = m.step(1., [self.candidate('2', -3.1), self.candidate('1', 1.)], Feedback(1., 3.1), None)
        self.assertEqual(c.id, '2')

    def test_no_fresh_candidate_or_feedback_is_invalid(self):
        self.assertFalse(self.step().valid)
        self.assertFalse(self.step(candidates=[self.candidate(stamp=0.)]).valid)
        self.assertFalse(self.step(candidates=[self.candidate()], feedback=False).valid)
        self.assertFalse(self.step(candidates=[self.candidate(stamp=2.)]).valid)

    def test_candidate_lock_and_timeout_discards_old_cache(self):
        c = self.step(candidates=[self.candidate('2')])
        d = self.step(1.1, [self.candidate('1', stamp=1.1)])
        self.assertEqual((d.token, d.id), (c.token, '2'))
        d = self.step(3.01, [self.candidate(stamp=1.1)])
        self.assertFalse(d.valid)
        d = self.step(3.02, [self.candidate(stamp=3.02)])
        self.assertTrue(d.valid)
        self.assertNotEqual(d.token, c.token)

    def test_wrong_id_direction_or_token_does_not_handoff(self):
        c = self.step(candidates=[self.candidate()])
        for id, yaw, token in [('2', .2, c.token), ('1', 2., c.token), ('1', .2, c.token+1)]:
            o = Observation(1.01, token, id, yaw, True, True, 1.01, 'target')
            self.assertEqual(self.step(1.01, obs=o).mode, SEARCH)

    def test_stability_requires_distinct_real_images(self):
        c = self.step(candidates=[self.candidate()])
        o = Observation(1.01, c.token, '1', .2, True, True, 1.01, 'target')
        self.assertEqual(self.step(1.01, obs=o).mode, SEARCH)
        self.assertEqual(self.step(1.02, obs=o).mode, SEARCH)
        bad = Observation(1.025, c.token, '1', .2, False, True, 1.01, 'target')
        self.assertEqual(self.step(1.025, obs=bad).mode, SEARCH)
        for t in (1.03, 1.04):
            c = self.step(t, obs=Observation(t, c.token, '1', .2, True, True, t, 'target'))
        self.assertEqual(c.mode, TRACKING)
        self.assertFalse(c.search_enabled)

    def test_loss_from_real_match_no_second_wait_and_resume_fresh(self):
        c = self.acquire()
        self.assertEqual(c.mode, TRACKING)
        o = Observation(1.2, c.token, '1', .2, False, True, 1.02, 'prediction')
        self.assertEqual(self.step(1.2, obs=o).mode, TRACKING)
        self.assertEqual(self.step(1.321, obs=o).mode, SEARCH)
        self.assertFalse(self.step(1.33, [self.candidate(stamp=1.2)]).valid)
        self.assertTrue(self.step(1.34, [self.candidate(stamp=1.34)]).valid)

    def test_tracking_ignores_higher_priority_aux(self):
        c = self.acquire()
        d = self.step(1.03, [self.candidate('2', 2., 1.03)])
        self.assertEqual(d.mode, TRACKING)
        self.assertEqual(d.token, c.token)

    def test_time_reversal_clears_target(self):
        self.acquire()
        c = self.step(.5)
        self.assertEqual(c.mode, SEARCH)
        self.assertFalse(c.valid)

    def test_stale_or_nonfinite_observation_cannot_enable_tracking(self):
        c = self.step(candidates=[self.candidate()])
        for t, yaw in [(.2, .2), (2., .2), (1.01, float('nan'))]:
            o = Observation(t, c.token, '1', yaw, True, True, t, 'bad')
            self.assertEqual(self.step(1.01, obs=o).mode, SEARCH)

    def test_stability_expires_when_images_stop(self):
        c = self.step(candidates=[self.candidate()])
        o = Observation(1.01, c.token, '1', .2, True, True, 1.01, 'target')
        self.step(1.01, obs=o)
        self.step(1.25)
        o = Observation(1.26, c.token, '1', .2, True, True, 1.26, 'target')
        self.assertEqual(self.step(1.26, obs=o).mode, SEARCH)

    def test_wrong_id_image_breaks_stability(self):
        c = self.step(candidates=[self.candidate()])
        self.step(1.01, obs=Observation(1.01, c.token, '1', .2, True, True, 1.01, 'target'))
        self.step(1.02, obs=Observation(1.02, c.token, '2', .2, True, True, 1.02, 'wrong'))
        self.assertEqual(self.step(1.03, obs=Observation(1.03, c.token, '1', .2, True, True, 1.03, 'target')).mode, SEARCH)

    def test_invalid_configuration_rejected(self):
        for kw in ({'loss_timeout': -1}, {'stable_frames': 0}, {'direction_tolerance': float('nan')}):
            with self.assertRaises(ValueError): Manager(**kw)

if __name__ == '__main__': unittest.main()
