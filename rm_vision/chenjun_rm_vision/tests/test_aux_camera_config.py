"""Driver launch contract, without requiring ROS or opening a camera."""
import importlib.util
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location('aux_camera_config',
    ROOT / 'rm_vision_bringup/launch/aux_camera_config.py')


class AuxCameraConfigTest(unittest.TestCase):
    def load(self):
        self.assertTrue(Path(SPEC.origin).is_file(), 'four-camera configuration helper is missing')
        module = importlib.util.module_from_spec(SPEC)
        SPEC.loader.exec_module(module)
        return module

    def config(self):
        return {f'/search_{name}': {'ros__parameters': {
            'device': f'/dev/video{2*i}', 'width': 1280, 'height': 720, 'fps': 30}}
            for i, name in enumerate(('front', 'left', 'rear', 'right'))}

    def test_four_distinct_raw_mjpeg_drivers_at_capture_resolution(self):
        specs = self.load().camera_specs(self.config())
        self.assertEqual([s['camera'] for s in specs], ['front', 'left', 'rear', 'right'])
        self.assertEqual(len({s['namespace'] for s in specs}), 4)
        self.assertEqual(len({s['topic'] for s in specs}), 4)
        for s in specs:
            p = s['parameters']
            self.assertEqual(p['pixel_format'], 'raw_mjpeg')
            self.assertEqual((p['image_width'], p['image_height']), (1280, 720))
            self.assertEqual(p['camera_info_url'], '')
            self.assertNotIn('output_width', p)
            self.assertNotIn('output_height', p)
            self.assertEqual(p['io_method'], 'mmap')

    def test_missing_or_invalid_camera_config_is_explicit(self):
        module = self.load()
        with self.assertRaises(ValueError): module.camera_specs({})
        config = self.config()
        config['/search_front']['ros__parameters']['width'] = 0
        with self.assertRaises(ValueError): module.camera_specs(config)
        config = self.config()
        config['/search_left']['ros__parameters']['device'] = '/dev/video0'
        with self.assertRaises(ValueError): module.camera_specs(config)


if __name__ == '__main__': unittest.main()
