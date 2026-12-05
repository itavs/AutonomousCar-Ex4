"""Small task-5 checks, not the task-8 comprehensive testing strategy."""

import argparse
from pathlib import Path
from types import SimpleNamespace
import unittest

import numpy as np
from PIL import Image, ImageDraw

from .controller import ImageController
from .runtime import CameraFeed


def corridor(offset=0, neighbor=False):
    """Perspective fixture: shift the far road, leaving the near ego corridor."""
    image = Image.new('RGB', (320, 180), (190, 170, 110))
    draw = ImageDraw.Draw(image)
    if neighbor:
        draw.polygon([(0, 85), (80, 85), (20, 125), (0, 125)], fill=(27, 31, 39))
    left, right = [], []
    for y in range(84, 180):
        center = 160 + offset * (180-y)/96
        half = (y-82.8)*1.8
        left.append((center-half, y))
        right.append((center+half, y))
    draw.polygon(left+right[::-1], fill=(27, 31, 39))
    draw.line(left, fill=(238, 238, 225), width=3)
    draw.line(right, fill=(238, 238, 225), width=3)
    return np.asarray(image)


class ControllerChecks(unittest.TestCase):
    def test_image_changes_command_direction(self):
        left = ImageController().update(corridor(-65))
        right = ImageController().update(corridor(65))
        self.assertLess(left.steering, -.15)
        self.assertGreater(right.steering, .15)
        self.assertGreater(left.throttle, 0)
        self.assertGreater(right.throttle, 0)

    def test_no_visual_evidence_brakes(self):
        for color in [0, 255, 30]:
            with self.subTest(color=color):
                decision = ImageController().update(np.full((180, 320, 3), color, np.uint8))
                self.assertEqual(decision.throttle, 0)
                self.assertEqual(decision.brake, 1)

    def test_neighbor_does_not_replace_ego_corridor(self):
        clean = ImageController().update(corridor(40))
        distractor = ImageController().update(corridor(40, neighbor=True))
        self.assertGreater(distractor.steering, 0)
        self.assertAlmostEqual(clean.steering, distractor.steering, delta=.12)

    def test_conflicting_near_corridors_brake(self):
        image = corridor().copy()
        image[:, 145:176] = (90, 140, 55)
        decision = ImageController().update(image)
        self.assertEqual(decision.brake, 1)
        self.assertEqual(decision.throttle, 0)

    def test_one_border_can_be_inferred(self):
        controller = ImageController()
        controller.update(corridor())
        decision = controller.update(corridor(65))
        self.assertEqual(decision.reason, 'one_boundary_inferred')
        self.assertGreater(decision.steering, 0)

    def test_stale_feed_is_not_reused_and_terminal_is_visible(self):
        handler = SimpleNamespace(fns={'telemetry': lambda message: None},
                                  image_array=corridor(), x=0, y=0, z=0, yaw=0,
                                  cte=0, lap_count=0, over=False)
        feed = CameraFeed(handler)
        self.assertIsNone(feed.next(0, timeout=.01))
        handler.fns['telemetry']({})
        packet = feed.next(0, timeout=.01)
        self.assertEqual(packet['sequence'], 1)
        self.assertIsNone(feed.next(1, timeout=.01))
        handler.over = True
        handler.fns['telemetry']({})
        self.assertTrue(feed.next(1, timeout=.01)['terminated'])
        handler.fns['aborted']({})
        self.assertTrue(feed.disconnected)
        self.assertIsNone(feed.next(2, timeout=.01))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--corner', type=Path, help='Optional local FPV left-corner frame; also test its mirror.')
    args = parser.parse_args()
    suite = unittest.defaultTestLoader.loadTestsFromTestCase(ControllerChecks)
    result = unittest.TextTestRunner(verbosity=2).run(suite)
    if not result.wasSuccessful():
        raise SystemExit(1)
    if args.corner:
        image = np.asarray(Image.open(args.corner).convert('RGB'))
        left = ImageController().update(image)
        right = ImageController().update(image[:, ::-1].copy())
        print(f'Captured corner={left.steering:+.3f}; mirrored corner={right.steering:+.3f}')
        if not (left.steering < -.1 and right.steering > .1):
            raise SystemExit('Captured/mirrored corner direction check failed.')
