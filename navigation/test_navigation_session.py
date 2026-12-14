"""Lifecycle/concurrency checks without ROS, simulator state, or robot motion."""
import asyncio
import threading
import unittest

from navigation_session import NavigationSession, UnsupportedAction


class FakeRobot:
    def __init__(self):
        self.started = threading.Event()
        self.halted = threading.Event()
        self.release = threading.Event()
        self.block = False
        self.fail = False
        self.before_publish = None
        self.actions = []
        self.commands = []

    def perform(self, action, control):
        self.actions.append(action)
        self.started.set()
        if self.fail:
            raise RuntimeError('检测到碰撞或运动受阻；已停车')
        if self.before_publish is not None:
            if not self.before_publish.wait(2):
                raise RuntimeError('test synchronization timed out')
        while True:
            control.publish(self.commands.append, action)
            if not self.block or self.release.wait(0.01):
                return

    def halt(self):
        self.commands.append('ZERO')
        self.halted.set()


class NavigationSessionTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.robot = FakeRobot()
        self.now = [0.0]
        self.session = NavigationSession(
            self.robot.perform, self.robot.halt, clock=lambda: self.now[0])

    async def wait_started(self):
        self.assertTrue(await asyncio.to_thread(self.robot.started.wait, 2))

    async def test_stop_then_new_destination(self):
        stop = await self.session.step(['STOP'])
        self.assertEqual(stop['status'], 'stopped')
        self.assertFalse(stop['terminated'])
        move = await self.session.step(['TURN_LEFT', 'MOVE_FORWARD'])
        self.assertEqual(move['status'], 'completed')
        self.assertEqual(move['executed'], 2)
        self.assertEqual(move['remaining'], 497)
        self.assertEqual(self.robot.actions, ['TURN_LEFT', 'MOVE_FORWARD'])

    async def test_optional_camera_capability_does_not_end_navigation(self):
        def perform(action, control):
            if action == 'LOOK_UP':
                raise UnsupportedAction('相机俯仰不可用')
            self.robot.perform(action, control)
        self.session = NavigationSession(perform, self.robot.halt)
        unavailable = await self.session.step(['LOOK_UP', 'MOVE_FORWARD'])
        self.assertEqual(unavailable['status'], 'unsupported')
        self.assertFalse(unavailable['terminated'])
        self.assertEqual(unavailable['executed'], 0)
        self.assertEqual(unavailable['attempted'], 1)
        following = await self.session.step(['MOVE_FORWARD'])
        self.assertEqual(following['status'], 'completed')
        self.assertEqual(self.robot.actions, ['MOVE_FORWARD'])

    async def test_stop_discards_trailing_actions(self):
        result = await self.session.step(['MOVE_FORWARD', 'STOP', 'TURN_LEFT'])
        self.assertEqual(result['status'], 'stopped')
        self.assertEqual(result['executed'], 2)
        self.assertEqual(result['attempted'], 2)
        self.assertFalse(result['terminated'])
        self.assertEqual(self.robot.actions, ['MOVE_FORWARD'])
        result = await self.session.step(['LOOK_UP'])
        self.assertEqual(result['status'], 'completed')

    async def test_leading_stop_does_not_execute_remainder(self):
        result = await self.session.step(['STOP', 'MOVE_FORWARD'])
        self.assertEqual(result['executed'], 1)
        self.assertEqual(self.robot.actions, [])

    async def test_end_session_is_permanent(self):
        result = await self.session.step(['LOOK_DOWN', 'END_SESSION', 'MOVE_FORWARD'])
        self.assertEqual(result['status'], 'ended')
        self.assertEqual(result['executed'], 2)
        self.assertEqual(result['termination_reason'], 'end_session')
        for action in ('STOP', 'MOVE_FORWARD', 'LOOK_UP', 'END_SESSION'):
            result = await self.session.step([action])
            self.assertTrue(result['terminated'])
            self.assertEqual(result['executed'], 0)
            self.assertEqual(result['remaining'], 498)
        self.assertEqual(self.robot.actions, ['LOOK_DOWN'])

    async def test_interrupt_movement_and_camera_then_resume(self):
        for action in ('MOVE_FORWARD', 'LOOK_DOWN'):
            with self.subTest(action=action):
                self.setUp()
                self.robot.block = True
                pending = asyncio.create_task(self.session.step([action] * 20))
                await self.wait_started()
                stop = await asyncio.wait_for(self.session.step(['STOP']), 2)
                result = await asyncio.wait_for(pending, 2)
                self.assertEqual(stop['status'], 'stopped')
                self.assertFalse(stop['terminated'])
                self.assertEqual(result['status'], 'interrupted')
                self.assertEqual(result['executed'], 0)
                self.assertEqual(result['attempted'], 1)
                self.assertEqual(result['remaining'], 498)
                self.assertEqual(self.robot.actions, [action])
                self.assertEqual(self.robot.commands[-1], 'ZERO')
                self.robot.block = False
                result = await self.session.step(['TURN_RIGHT'])
                self.assertEqual(result['status'], 'completed')

    async def test_stop_gates_a_command_already_about_to_publish(self):
        self.robot.before_publish = threading.Event()
        pending = asyncio.create_task(self.session.step(['MOVE_FORWARD', 'TURN_LEFT']))
        await self.wait_started()
        stop = asyncio.create_task(self.session.step(['STOP']))
        self.assertTrue(await asyncio.to_thread(self.robot.halted.wait, 2))
        self.robot.before_publish.set()
        await asyncio.wait_for(stop, 2)
        result = await asyncio.wait_for(pending, 2)
        self.assertEqual(result['status'], 'interrupted')
        self.assertNotIn('MOVE_FORWARD', self.robot.commands)
        self.assertNotIn('TURN_LEFT', self.robot.actions)

    async def test_busy_request_is_not_queued(self):
        self.robot.block = True
        pending = asyncio.create_task(self.session.step(['MOVE_FORWARD']))
        await self.wait_started()
        result = await self.session.step(['TURN_LEFT'])
        self.assertEqual(result['status'], 'busy')
        self.assertEqual(result['attempted'], 0)
        await self.session.step(['STOP'])
        await pending
        self.assertEqual(self.robot.actions, ['MOVE_FORWARD'])

    async def test_request_cancellation_parks_and_discards_remainder(self):
        self.robot.block = True
        pending = asyncio.create_task(self.session.step(['MOVE_FORWARD'] * 20))
        await self.wait_started()
        pending.cancel()
        with self.assertRaises(asyncio.CancelledError):
            await pending
        # STOP also waits for the cancelled worker's cleanup.
        result = await asyncio.wait_for(self.session.step(['STOP']), 2)
        self.assertFalse(result['terminated'])
        self.assertEqual(self.robot.actions, ['MOVE_FORWARD'])
        self.assertEqual(self.robot.commands[-1], 'ZERO')
        self.robot.block = False
        self.assertEqual((await self.session.step(['LOOK_UP']))['status'], 'completed')

    async def test_end_session_interrupts_active_batch(self):
        self.robot.block = True
        pending = asyncio.create_task(self.session.step(['MOVE_FORWARD'] * 20))
        await self.wait_started()
        result = await asyncio.wait_for(self.session.step(['END_SESSION']), 2)
        self.assertEqual(result['status'], 'ended')
        self.assertTrue(result['terminated'])
        self.assertEqual((await pending)['status'], 'terminated')
        self.assertEqual(len(self.robot.actions), 1)

    async def test_action_budget_cannot_be_reset_by_stop(self):
        self.session = NavigationSession(
            self.robot.perform, self.robot.halt, max_actions=3)
        await self.session.step(['STOP'])
        await self.session.step(['MOVE_FORWARD'])
        result = await self.session.step(['STOP'])
        self.assertEqual(result['status'], 'budget_exhausted')
        self.assertEqual(result['remaining'], 0)
        self.assertEqual(result['termination_reason'], 'action_budget')
        self.robot.halted.clear()
        result = await self.session.step(['STOP'])
        self.assertTrue(self.robot.halted.is_set())
        self.assertEqual(result['executed'], 0)
        self.assertEqual((await self.session.step(['LOOK_UP']))['attempted'], 0)

    async def test_last_allowed_action_finishes_without_extra_action(self):
        self.session = NavigationSession(
            self.robot.perform, self.robot.halt, max_actions=1)
        result = await self.session.step(['MOVE_FORWARD', 'TURN_LEFT'])
        self.assertEqual(result['status'], 'budget_exhausted')
        self.assertEqual(result['executed'], 1)
        self.assertEqual(self.robot.actions, ['MOVE_FORWARD'])

    async def test_time_budget_is_not_reset_by_stop(self):
        self.now[0] = 2399
        await self.session.step(['STOP'])
        self.now[0] = 2400
        result = await self.session.step(['MOVE_FORWARD'])
        self.assertEqual(result['status'], 'budget_exhausted')
        self.assertEqual(result['termination_reason'], 'time_budget')
        self.assertEqual(result['attempted'], 0)
        self.assertEqual(self.robot.actions, [])

    async def test_time_budget_interrupts_a_running_action(self):
        self.robot.block = True
        pending = asyncio.create_task(self.session.step(['MOVE_FORWARD'] * 20))
        await self.wait_started()
        self.now[0] = 2400
        result = await asyncio.wait_for(pending, 2)
        self.assertEqual(result['status'], 'budget_exhausted')
        self.assertEqual(result['attempted'], 1)
        self.assertEqual(result['executed'], 0)
        self.assertEqual(self.robot.commands[-1], 'ZERO')

    async def test_safety_error_stops_batch_and_charges_attempt(self):
        self.robot.fail = True
        result = await self.session.step(['MOVE_FORWARD', 'TURN_LEFT'])
        self.assertEqual(result['status'], 'error')
        self.assertIn('已停车', result['message'])
        self.assertEqual(result['remaining'], 499)
        self.assertEqual(result['attempted'], 1)
        self.assertEqual(result['executed'], 0)
        self.assertEqual(self.robot.commands[-1], 'ZERO')
        self.robot.fail = False
        self.assertEqual((await self.session.step(['LOOK_UP']))['status'], 'completed')

    async def test_invalid_batches_do_not_move_or_consume_budget(self):
        for actions in (None, 'STOP', [], ['INVALID'], [[]], [1], ['MOVE_FORWARD'] * 51):
            with self.subTest(actions=actions):
                result = await self.session.step(actions)
                self.assertEqual(result['status'], 'error')
                self.assertEqual(result['remaining'], 500)
                self.assertEqual(result['executed'], 0)
        self.assertEqual(self.robot.actions, [])

    async def test_shutdown_prevents_further_motion(self):
        self.robot.block = True
        pending = asyncio.create_task(self.session.step(['MOVE_FORWARD'] * 20))
        await self.wait_started()
        self.session.shutdown()
        result = await asyncio.wait_for(pending, 2)
        self.assertTrue(result['terminated'])
        self.assertEqual(len(self.robot.actions), 1)
        self.assertEqual((await self.session.step(['TURN_LEFT']))['executed'], 0)


if __name__ == '__main__':
    unittest.main()
