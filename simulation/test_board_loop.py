"""Closed-loop checks without a player, car, network or saved recordings."""
import unittest
from unittest.mock import patch

import cv2
from simulation.board_loop import run
from vehicle_control.racing import RacePulses


class BoardLoopTests(unittest.TestCase):
    def test_ground_curve_trace_both_directions(self):
        from vehicle_control.racing import AppRaceLink

        def ground_profile(vision, **kwargs):
            self.assertFalse(kwargs['physical'])
            link = AppRaceLink(vision, board_core=False, align=True, edge_align=True, **kwargs)
            vision.ground = True  # Select the live image policy only. Transport stays in memory.
            return link

        with (patch('simulation.board_loop.AppRaceLink', ground_profile),
              patch('socket.socket', side_effect=AssertionError('Network access'))):
            for direction in (-1, 1):
                with self.subTest(direction=direction):
                    result = run(radius=1.2, lock=14, app_range=True, short=True, direction=direction)
                    self.assertTrue(result['passed'], result)
                    self.assertGreater(result['min_clearance_m'], 0)

    def test_alignment_from_both_diagonals_on_ground_policy(self):
        """Exercise the ground tracker against a moving synthetic camera."""
        from math import radians
        from simulation import board_loop
        from vehicle_control.racing import AppRaceLink

        car_type = board_loop.Car
        self.addCleanup(cv2.setNumThreads, cv2.getNumThreads())
        cv2.setNumThreads(1)
        original_view = board_loop.Board.view
        for yaw,masked in ((-3,False),(3,False),(-3,True),(3,True)):
            packets = []

            def view(board,car):
                rgb = original_view(board,car)
                if masked and car.x<.55 and abs(car.yaw)>radians(2.6):
                    if yaw>0:
                        rgb[108:,:243] = 205
                    else:
                        rgb[108:,397:] = 205
                return rgb

            def start_pose(*args, **kwargs):
                if args:
                    kwargs['yaw'] = radians(yaw)
                return car_type(*args, **kwargs)

            class GroundPolicy(AppRaceLink):
                def __init__(self, *args, **kwargs):
                    super().__init__(*args, align=True, board_core=False, **kwargs)

                def correction(self):
                    turn = super().correction()
                    packets.append((turn, self.sequence[self.active_packets],
                                    self.evidence.get('single_edge'),self.recovery_start))
                    return turn

            with (self.subTest(yaw=yaw, masked=masked),
                  patch.object(board_loop.Board,'view',view),
                  patch('socket.socket', side_effect=AssertionError('Network access')),
                  patch.object(board_loop, 'AppRaceLink', GroundPolicy),
                  patch.object(board_loop, 'Car', start_pose)):
                result = run(direction=-1,lock=17,app_range=True,short=True)
                self.assertTrue(result['passed'],result)
                self.assertLess(packets[0][0]*yaw,0)
                self.assertEqual(packets[0][1],128)
                self.assertGreater(packets[1][1],128)
                if masked:
                    self.assertEqual(packets[0][2],'right' if yaw>0 else 'left')
                    self.assertIsNotNone(packets[0][3])
                    self.assertIsNone(packets[20][3])

    def test_inward_bias_on_right_bends(self):
        self.addCleanup(cv2.setNumThreads, cv2.getNumThreads())
        cv2.setNumThreads(1)
        with patch('socket.socket',side_effect=AssertionError('Network access')):
            for radius,offset in ((1.5,0.),(1.2,.015)):
                with self.subTest(radius=radius):
                    result = run(direction=1,lock=17,radius=radius,offset=offset,
                                 bias_deg=1,app_range=True,short=True)
                    self.assertTrue(result['passed'],result)
                    self.assertGreater(result['min_clearance_m'],0)

    def test_displaced_left_entry_keeps_turn_through_exit_with_right_bias(self):
        self.addCleanup(cv2.setNumThreads, cv2.getNumThreads())
        cv2.setNumThreads(1)
        with patch('socket.socket',side_effect=AssertionError('Network access')):
            result = run(direction=-1,lock=17,radius=1.2,offset=.015,bias_deg=1,
                         app_range=True,short=True)
        self.assertTrue(result['passed'],result)
        self.assertIsNotNone(result['first_curve_exit_s'],result)
        self.assertLessEqual(result['longest_curve_gap_s'],.05)
        self.assertGreaterEqual(result['peak_request'],.5)
        self.assertGreater(result['min_clearance_m'],0)
        self.assertIsNotNone(result['centered_after_exit_s'])
        self.assertTrue(result['neutral'])

    def test_tight_left_uses_extra_travel_and_centers_on_exit(self):
        self.addCleanup(cv2.setNumThreads, cv2.getNumThreads())
        cv2.setNumThreads(1)
        with patch('socket.socket',side_effect=AssertionError('Network access')):
            result = run(direction=-1,lock=14,radius=1.2,app_range=True,short=True)
        self.assertTrue(result['passed'],result)
        self.assertGreater(result['peak_request'],.375)
        self.assertLessEqual(result['peak_request'],.75)
        self.assertLess(result['centered_after_exit_s']-result['first_curve_exit_s'],.2)
        self.assertTrue(result['neutral'])

    def test_constant_right_bias_into_left_curve(self):
        self.addCleanup(cv2.setNumThreads, cv2.getNumThreads())
        cv2.setNumThreads(1)
        with patch('socket.socket',side_effect=AssertionError('Network access')):
            result = run(direction=-1,lock=17,app_range=True,short=True,bias_deg=1)
        self.assertTrue(result['passed'],result)
        self.assertLess(result['first_turn_command_s'],result['first_curve_entry_s'])
        self.assertLess(result['first_curve_exit_s'],12.)
        # Previous board policy averaged 10.7 mm on this approach.
        self.assertLess(result['approach_mae_m'], .010)
        self.assertLess(result['entry_error_m'], .035)
        self.assertGreater(result['min_clearance_m'],0)
        self.assertEqual(result['active_packets'],240)
        self.assertTrue(result['neutral'])

    def test_app_range_curve_exit_and_neutral(self):
        self.addCleanup(cv2.setNumThreads, cv2.getNumThreads())
        cv2.setNumThreads(1)
        with patch('socket.socket',side_effect=AssertionError('Network access')):
            result = run(direction=-1,lock=17,app_range=True,short=True)
        self.assertTrue(result['passed'],result)
        self.assertLess(result['first_turn_command_s'],result['first_curve_entry_s'])
        self.assertLess(result['first_curve_entry_s'],result['first_curve_exit_s'])
        self.assertLessEqual(result['longest_curve_gap_s'],.1)
        self.assertGreater(result['min_clearance_m'],0)
        self.assertTrue(result['neutral'])

    def test_weaker_steering_completes_left_lap(self):
        self.addCleanup(cv2.setNumThreads, cv2.getNumThreads())
        cv2.setNumThreads(1)
        with patch('socket.socket', side_effect=AssertionError('Network access')):
            result = run(direction=-1, lock=17)
        self.assertTrue(result['passed'], result)
        self.assertEqual(result['exits'], 0)
        self.assertTrue(result['neutral'])

    def test_brief_pulse_and_center_slots(self):
        policy = RacePulses()
        turns = [policy.sample(dict(frame_sequence=i, correction_pct=6., limited=False,
                                    brief=True, lateral_px=10., heading_px=3.))
                 for i in range(9)]
        self.assertEqual(turns, [0., .25]+[0.]*7)

    def test_offset_approach_turns_before_curve_and_finishes(self):
        self.addCleanup(cv2.setNumThreads, cv2.getNumThreads())
        cv2.setNumThreads(1)
        with patch('socket.socket', side_effect=AssertionError('Network access')):
            result = run(offset=.03)
        self.assertTrue(result['passed'], result)
        self.assertLess(result['first_turn_command_s'], result['first_curve_entry_s'])

    def test_closed_loop_and_disabled_steering(self):
        self.addCleanup(cv2.setNumThreads, cv2.getNumThreads())
        cv2.setNumThreads(1)
        with patch('socket.socket',side_effect=AssertionError('Network access')):
            result = run()
            self.assertTrue(result['passed'], result)
            self.assertGreaterEqual(result['gates'], 4)
            self.assertGreater(result['min_clearance_m'], 0)
            self.assertEqual(result['frames'], 1500)
            self.assertTrue(result['neutral'])
            failed = run(lock=0)
            self.assertFalse(failed['passed'])
            self.assertEqual(failed['lap_finish_s'], [])
            self.assertEqual(failed['stop'], 'no corrective response')
            self.assertTrue(failed['neutral'])

    def test_body_overlap_even_when_center_inside(self):
        from simulation.board_loop import AXIS, Board, Car, Lap
        board = Board(1.5,2.4,AXIS)
        laps = Lap(board,1)
        car = Car(0,-1.28)
        self.assertLess(abs(board.offset(car.x,car.y)),.25)
        self.assertLess(laps.observe(car,0.),0.)
        self.assertEqual(laps.exits,1)
        self.assertEqual(laps.times,[])
