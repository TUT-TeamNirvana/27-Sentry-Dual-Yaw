import sys
import unittest
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'rm_vision_manager'))
from rm_vision_manager.simulation import run_scenario

class ReplayTest(unittest.TestCase):
    def test_search_handoff_occlusion_and_research(self):
        events = run_scenario()
        self.assertEqual([e['mode'] for e in events], [1, 1, 2, 2, 1, 1])
        self.assertEqual([e['valid'] for e in events], [True, True, True, True, False, True])
        self.assertNotEqual(events[0]['token'], events[-1]['token'])
        self.assertFalse(events[2]['aux_enabled'])
        self.assertTrue(events[-1]['aux_enabled'])
