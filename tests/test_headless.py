"""Headless integration tests; run with poetry run python -m unittest discover -s tests."""

import json
import os
from pathlib import Path
import struct
import tempfile
import unittest

import numpy as np

from makehuman.headless import HeadlessHuman
from makehuman.headless_render import Camera, SoftwareRenderer


class HeadlessTests(unittest.TestCase):
    def test_character_shape_pose_restore_and_render(self):
        cwd = os.getcwd()
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)
            with HeadlessHuman() as human:
                original = human.get_vertices()
                self.assertGreater(len(human.list_modifiers()), 10)
                self.assertIn('upperarm02.L', human.list_bones())
                human.set_modifier('macrodetails/Gender', 0.9)
                shaped = human.get_vertices()
                self.assertGreater(np.max(np.abs(original - shaped)), 1e-4)
                human.set_pose({'upperarm02.L': [0.9238795325, 0, 0, 0.3826834324]})
                posed = human.get_vertices()
                self.assertGreater(np.max(np.abs(posed - shaped)), 1e-4)
                human.set_modifier('macrodetails/Age', 0.7)
                after_shape_and_pose = human.get_vertices()
                self.assertIn('upperarm02.L', human.snapshot()['pose'])
                human.clear_pose()
                self.assertGreater(np.max(np.abs(after_shape_and_pose - human.get_vertices())), 1e-4)
                human.set_pose({'upperarm02.L': [0.9238795325, 0, 0, 0.3826834324]})
                posed = human.get_vertices()
                np.testing.assert_allclose(posed, after_shape_and_pose, atol=1e-5)
                state = human.snapshot()
                human.save_state(path / 'state.json')
                self.assertEqual(json.loads((path / 'state.json').read_text(encoding='utf-8')), state)
                human.clear_pose()
                human.set_modifier('macrodetails/Gender', 0.2)
                human.load_state(path / 'state.json')
                np.testing.assert_allclose(human.get_vertices(), posed, atol=1e-4)
                renderer = SoftwareRenderer(width=96, height=128)
                image, camera = renderer.render(human.get_visible_mesh())
                self.assertEqual(image.shape, (128, 96, 3))
                self.assertGreater(len(np.unique(image.reshape(-1, 3), axis=0)), 2)
                camera2 = human.render_png(path / 'human.png', renderer=renderer, camera=camera)
                self.assertEqual(camera, camera2)
                data = (path / 'human.png').read_bytes()
                self.assertEqual(data[:8], b'\x89PNG\r\n\x1a\n')
                self.assertEqual(struct.unpack('!II', data[16:24]), (96, 128))
                self.assertEqual(camera.project(np.array([camera.target]))[0, :2].tolist(), [48, 64])
            self.assertEqual(os.getcwd(), cwd)
            with self.assertRaises(RuntimeError):
                human.get_vertices()

    def test_validation_is_atomic_and_session_is_exclusive(self):
        with HeadlessHuman() as human:
            before = human.get_vertices()
            value = human.get_modifier('macrodetails/Gender')
            with self.assertRaises(ValueError):
                human.set_modifiers({'macrodetails/Gender': 0.9, 'macrodetails/Age': float('nan')})
            self.assertEqual(value, human.get_modifier('macrodetails/Gender'))
            with self.assertRaises(KeyError):
                human.set_pose({'not-a-bone': [1, 0, 0, 0]})
            with self.assertRaises(ValueError):
                human.set_pose({'upperarm02.L': [0, 0, 0, 0]})
            with self.assertRaises(RuntimeError):
                HeadlessHuman()
            np.testing.assert_array_equal(before, human.get_vertices())

    def test_camera_projects_top_left_coordinates(self):
        camera = Camera(100, 100, (0, 0, 5), (0, 0, 0), fov_y=90)
        points = camera.project([[0, 0, 0], [1, 1, 0], [0, 0, 6]])
        np.testing.assert_allclose(points[0], [50, 50, 5])
        np.testing.assert_allclose(points[1], [60, 40, 5])
        self.assertTrue(np.isnan(points[2, :2]).all())


if __name__ == '__main__':
    unittest.main()