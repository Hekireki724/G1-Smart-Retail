"""Exercise the live speed API with real protobufs and no simulator or sockets."""
import io
import json
import os
from pathlib import Path
import sys
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.physics_pb2 import Physics
from gz.msgs10.world_stats_pb2 import WorldStatistics

APP = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(APP))
from codex_g1 import environment_adapter as adapter
from codex_g1.district import District, transport_worker
from codex_g1.simulation_speed import SimulationSpeed


def stats(real, sim, paused=False):
    msg = WorldStatistics(paused=paused, real_time_factor=99.)
    for stamp, seconds in ((msg.real_time, real), (msg.sim_time, sim)):
        stamp.sec, stamp.nsec = divmod(round(seconds * 1e9), 10**9)
    return msg


class SpeedTests(unittest.TestCase):
    def setUp(self):
        self.call = Mock(return_value=True)
        self.speed = SimulationSpeed(self.call)
        self.speed.on_stats(stats(1, 2))

    def test_only_change_pacing_and_measure_the_clocks_independently(self):
        self.speed.on_stats(stats(2, 3))
        self.assertEqual(self.speed.state(), dict(target=1, measured=1.))
        self.assertEqual(self.speed.change(3), dict(target=3, measured=None))
        self.call.assert_called_once_with('set_physics', Physics(real_time_factor=3))
        self.speed.on_stats(stats(3, 4))
        self.speed.on_stats(stats(3.5, 5.25))
        self.assertIsNone(self.speed.state()['measured'])
        self.speed.on_stats(stats(4, 6.5))
        self.assertEqual(self.speed.state(), dict(target=3, measured=2.5))
        for second in range(5, 9):
            self.speed.on_stats(stats(second, 6.5 + 3 * (second-4)))
        self.assertEqual(self.speed.state()['measured'], 3.)
        self.assertEqual(self.speed.change(1), dict(target=1, measured=None))
        self.call.assert_called_with('set_physics', Physics(real_time_factor=1))

    def test_live_feedback_interval_preserves_fast_launch_cadence(self):
        from codex_g1 import adaptive_speed
        controller = SimpleNamespace(simulation_speed=self.speed)
        self.assertEqual(adaptive_speed.feedback_interval(controller, .05), .05)
        self.speed.change(3)
        self.assertAlmostEqual(adaptive_speed.feedback_interval(controller, .05), .05 / 3)
        for delay in (adaptive_speed.ROUTE_POLL_SECONDS, adaptive_speed.STATION_POLL_SECONDS):
            expected = delay if adaptive_speed.FAST_SIM else delay / 3
            self.assertAlmostEqual(adaptive_speed.feedback_interval(controller, delay), expected)
        self.speed.change(1)
        self.assertAlmostEqual(adaptive_speed.feedback_interval(controller, .05), .05)

    def test_pause_stale_data_and_clock_restart_discard_old_window(self):
        with patch('codex_g1.simulation_speed.time.monotonic', return_value=10.) as clock:
            self.speed.on_stats(stats(2, 3))
            self.speed.on_stats(stats(3, 4))
            self.assertEqual(self.speed.state()['measured'], 1.)
            clock.return_value = 13.
            self.assertIsNone(self.speed.state()['measured'])
            with self.assertRaises(RuntimeError):
                self.speed.change(3)
            self.speed.on_stats(stats(5, 6))
            self.assertIsNone(self.speed.state()['measured'])
            self.speed.on_stats(stats(6, 7))
            self.speed.on_stats(stats(0, 0))
            self.assertIsNone(self.speed.state()['measured'])
            self.speed.on_stats(stats(1, 1))
            self.speed.on_stats(stats(1, 1, paused=True))
            self.assertIsNone(self.speed.state()['measured'])
            self.call.assert_not_called()

    def test_competing_write_rejected_while_reads_and_samples_continue(self):
        def change_in_progress(*args):
            with self.assertRaises(BlockingIOError):
                self.speed.change(1)
            self.speed.on_stats(stats(2, 3))
            self.assertEqual(self.speed.state(), dict(target=1, measured=1.))
            return True
        self.call.side_effect = change_in_progress
        self.speed.change(3)
        self.assertEqual(self.call.call_count, 1)

    def test_rejected_request_keeps_last_acknowledged_target(self):
        self.call.side_effect = [False, TimeoutError('timeout'), True]
        for error in (RuntimeError, TimeoutError):
            with self.assertRaises(error):
                self.speed.change(3)
            self.assertEqual(self.speed.state()['target'], 1)
        self.assertEqual(self.speed.change(1)['target'], 1)
        self.assertEqual(self.call.call_count, 3)

    def test_paced_mode_still_reports_observed_time_and_restores_native_1x(self):
        speed = SimulationSpeed(self.call, paced=True)
        speed.on_stats(stats(0, 0))
        speed.change(3)
        self.call.assert_called_with('set_physics', Physics(real_time_factor=6))
        speed.on_stats(stats(1, 3))
        speed.on_stats(stats(2, 5.4))
        self.assertEqual(speed.state(), dict(target=3, measured=2.4))
        speed.change(1)
        self.call.assert_called_with('set_physics', Physics(real_time_factor=1))

    def test_physics_pacer_borrows_between_steps_but_discards_long_stalls(self):
        from codex_g1.simulation_speed import PhysicsPacer
        pacer = PhysicsPacer()
        elapsed = [0.]
        def wait(delay):
            elapsed[0] += delay
        with patch('codex_g1.simulation_speed.time.monotonic', side_effect=lambda: elapsed[0]), \
             patch('codex_g1.simulation_speed.time.sleep', side_effect=wait):
            pacer.tick(0.)
            for i in range(1, 301):
                wait(.004 if i % 2 else .001)
                pacer.tick(i * .01)
            self.assertAlmostEqual(elapsed[0], 1.)
            wait(10.)
            for i in range(301, 331):
                pacer.tick(i * .01)
            # The first tick after the stall resets the origin. 29 steps remain.
            resumed = 11. + 29 * .01 / 3 - .020
            self.assertAlmostEqual(elapsed[0], resumed)
            pacer.tick(0.)
            pacer.tick(.01)
            self.assertAlmostEqual(elapsed[0], resumed + .01 / 3)

    def test_payload_step_follows_grip_and_retains_selected_factor(self):
        speed = SimulationSpeed(self.call, paced=True)
        speed.on_stats(stats(0, 0))
        speed.change(3)
        speed.payload(True)
        self.call.assert_called_with('set_physics', Physics(real_time_factor=6, max_step_size=.005))
        speed.payload(True)
        self.assertEqual(self.call.call_count, 2)
        speed.change(1)
        self.call.assert_called_with('set_physics', Physics(real_time_factor=1))
        speed.payload(False)
        self.call.assert_called_with('set_physics', Physics(real_time_factor=1, max_step_size=.01))
        self.call.reset_mock()
        self.speed.payload(True)
        self.speed.payload(False)
        self.call.assert_not_called()

    def test_payload_change_retries_after_missing_acknowledgement(self):
        speed = SimulationSpeed(self.call, paced=True)
        self.call.side_effect = [False, True]
        with self.assertRaises(RuntimeError):
            speed.payload(True)
        speed.payload(True)
        self.assertEqual(self.call.call_count, 2)
        self.assertEqual(speed.state()['target'], 1)

    def test_worker_requires_physics_acknowledgement(self):
        partition = 'g1_course_acceptance_test_clock'
        message = Physics(real_time_factor=3.)
        payload = ('set_physics', message.SerializeToString())
        pipe = Mock()
        pipe.recv.side_effect = [payload, payload, EOFError()]
        with patch.dict(os.environ, GZ_PARTITION=partition, ROS_DOMAIN_ID='0'), \
                patch('gz.transport13.Node') as node:
            request = node.return_value.request
            request.side_effect = [(True, Boolean(data=False)), (True, Boolean(data=True))]
            transport_worker(pipe, partition)
            request.assert_called_with('/world/classroom/set_physics/blocking', message,
                                       Physics, Boolean, 2000)
        self.assertFalse(pipe.send.call_args_list[0].args[0][0])
        pipe.send.assert_called_with((True, True))

    def test_busy_transport_and_late_reply_do_not_corrupt_scene_receipts(self):
        district = District.__new__(District)
        district.transport_process = Mock()
        district.transport_lock = threading.Lock()
        conn = district.transport_connection = Mock()
        with district.transport_lock, self.assertRaises(BlockingIOError):
            district.transport('set_physics')
        conn.send.assert_not_called()
        conn.poll.side_effect = [False, True, True]
        conn.recv.side_effect = [(True, True), (True, ['robot'])]
        with self.assertRaises(TimeoutError):
            district.transport('set_physics')
        district.transport_process.terminate.assert_not_called()
        self.assertEqual(district.entities(), {'robot'})

    def request(self, data=None, *, resetting=False):
        lock = Mock()
        lock.state.return_value = {'busy': resetting}
        env = SimpleNamespace(ui_motion_lock=lock, district=SimpleNamespace(simulation=self.speed),
                              course=Mock())
        env.course.state.return_value = dict(busy=True, task={'status': 'running'})
        handler = adapter.Handler.__new__(adapter.Handler)
        handler.path = '/course/speed' if data is not None else '/course/state'
        handler.headers = {'content-length': str(len(data or b''))}
        handler.rfile = io.BytesIO(data or b'')
        with patch.object(adapter, 'ENV', env), patch.object(adapter, '_json_response') as respond:
            handler.do_POST() if data is not None else handler.do_GET()
        lock.acquire.assert_not_called()
        lock.start.assert_not_called()
        env.course.cancel.assert_not_called()
        _, result, *status = respond.call_args.args
        return status[0] if status else 200, result

    def test_speed_endpoint_validates_input_and_protects_mode_switches(self):
        for data in (b'{', b'[]', b'{}', b'{"factor":3,"max_step_size":1}',
                     b'{"factor":true}', b'{"factor":"3"}', b'{"factor":2}', b'{"factor":1.5}'):
            self.assertEqual(self.request(data)[0], 400)
        self.assertEqual(self.request(b'{"factor":3}', resetting=True)[0], 409)
        self.call.assert_not_called()
        self.call.side_effect = [BlockingIOError('busy'), TimeoutError('timeout')]
        for status in (409, 503):
            self.assertEqual(self.request(b'{"factor":3}')[0], status)
            self.assertEqual(self.request()[1]['simulation']['target'], 1)

    def test_live_order_keeps_running_during_speed_switch(self):
        expected = {'target': 3, 'measured': None}
        self.assertEqual(self.request(b'{"factor":3}'), (200, {'simulation': expected}))
        code, state = self.request()
        self.assertEqual(code, 200)
        self.assertEqual(state['simulation'], expected)
        self.assertEqual(state['task']['status'], 'running')
