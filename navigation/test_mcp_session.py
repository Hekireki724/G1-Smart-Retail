"""Exercise real MCP dispatch with fake motion; never connects to Gazebo."""
import asyncio
from datetime import timedelta
import json
import unittest

from mcp.server.fastmcp import Context, FastMCP
from mcp.shared.exceptions import McpError
from mcp.types import CancelledNotification, CancelledNotificationParams, ClientNotification
from mcp.shared.memory import create_connected_server_and_client_session

from navigation_session import NavigationSession
from test_navigation_session import FakeRobot


def parsed(result):
    if result.isError:
        raise AssertionError(result)
    return json.loads(next(c.text for c in result.content if c.type == 'text'))


class MCPControlTests(unittest.IsolatedAsyncioTestCase):
    async def test_concurrent_stop_and_next_goal_over_mcp(self):
        robot = FakeRobot()
        robot.block = True
        navigation = NavigationSession(robot.perform, robot.halt)
        server = FastMCP('g1_navigation_test')
        server.add_tool(navigation.step, name='step')
        async with create_connected_server_and_client_session(
                server, read_timeout_seconds=timedelta(seconds=3)) as client:
            tools = (await client.list_tools()).tools
            self.assertIn('END_SESSION', tools[0].description)
            pending = asyncio.create_task(client.call_tool(
                'step', {'actions': ['MOVE_FORWARD'] * 20}))
            self.assertTrue(await asyncio.to_thread(robot.started.wait, 2))
            stopped = parsed(await asyncio.wait_for(
                client.call_tool('step', {'actions': ['STOP']}), 2))
            self.assertEqual(stopped['status'], 'stopped')
            self.assertFalse(stopped['terminated'])
            interrupted = parsed(await asyncio.wait_for(pending, 2))
            self.assertEqual(interrupted['status'], 'interrupted')
            self.assertEqual(robot.actions, ['MOVE_FORWARD'])
            robot.block = False
            result = parsed(await client.call_tool('step', {'actions': ['LOOK_UP']}))
            self.assertEqual(result['status'], 'completed')
            result = parsed(await client.call_tool('step', {'actions': ['END_SESSION']}))
            self.assertEqual(result['status'], 'ended')
            result = parsed(await client.call_tool('step', {'actions': ['MOVE_FORWARD']}))
            self.assertEqual(result['status'], 'terminated')

    async def test_mcp_request_cancellation_halts_motion(self):
        robot = FakeRobot()
        robot.block = True
        navigation = NavigationSession(robot.perform, robot.halt)
        server = FastMCP('g1_navigation_test')
        request_ids = []

        @server.tool()
        async def step(actions: list[str], ctx: Context) -> dict:
            request_ids.append(ctx.request_context.request_id)
            return await navigation.step(actions)
        async with create_connected_server_and_client_session(
                server, read_timeout_seconds=timedelta(seconds=3)) as client:
            pending = asyncio.create_task(client.call_tool(
                'step', {'actions': ['MOVE_FORWARD'] * 20}))
            self.assertTrue(await asyncio.to_thread(robot.started.wait, 2))
            # Cancelling only the client's local wait does not emit this
            # protocol notification in the installed SDK.
            await client.send_notification(ClientNotification(
                CancelledNotification(params=CancelledNotificationParams(
                    requestId=request_ids[0], reason='destination changed'))))
            with self.assertRaises(McpError):
                await pending
            self.assertTrue(await asyncio.to_thread(robot.halted.wait, 2))
            self.assertEqual(robot.commands[-1], 'ZERO')
            self.assertEqual(robot.actions, ['MOVE_FORWARD'])
            # Explicit STOP acknowledges cleanup, then a new goal can run.
            result = parsed(await client.call_tool('step', {'actions': ['STOP']}))
            self.assertFalse(result['terminated'])
            robot.block = False
            result = parsed(await client.call_tool('step', {'actions': ['TURN_LEFT']}))
            self.assertEqual(result['status'], 'completed')

    async def test_disconnect_halts_background_motion(self):
        robot = FakeRobot()
        robot.block = True
        navigation = NavigationSession(robot.perform, robot.halt)
        server = FastMCP('g1_navigation_test')
        server.add_tool(navigation.step, name='step')
        async with create_connected_server_and_client_session(
                server, read_timeout_seconds=timedelta(seconds=3)) as client:
            pending = asyncio.create_task(client.call_tool(
                'step', {'actions': ['MOVE_FORWARD'] * 20}))
            self.assertTrue(await asyncio.to_thread(robot.started.wait, 2))
        with self.assertRaises(McpError):
            await pending
        self.assertTrue(await asyncio.to_thread(robot.halted.wait, 2))
        self.assertEqual(robot.commands[-1], 'ZERO')
        self.assertEqual(robot.actions, ['MOVE_FORWARD'])


if __name__ == '__main__':
    unittest.main()
