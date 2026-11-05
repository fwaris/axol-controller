"""Configured SDK lift parameters and bounded operator jog tests."""
import sys
import unittest
from pathlib import Path
from types import ModuleType, SimpleNamespace
from unittest.mock import AsyncMock, Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from center_lift import CenterLift


class CenterLiftTests(unittest.IsolatedAsyncioTestCase):
    async def open_column(self, speed):
        config = SimpleNamespace(lift=True, lift_channel="configured-bus", lift_speed=speed)
        board = SimpleNamespace(start=AsyncMock())
        factory = Mock(return_value=board)
        modules = {name: ModuleType(name) for name in (
            "almond_axol", "almond_axol.robot", "almond_axol.settings",
            "almond_axol.robot.lift", "almond_axol.cli", "almond_axol.cli.can", "almond_axol.cli.can.setup")}
        modules["almond_axol.robot"].JellyConfig = object
        modules["almond_axol.settings"].shared_config = Mock(return_value=config)
        modules["almond_axol.robot.lift"].Lift = factory
        resolve = Mock(side_effect=lambda channel: channel)
        modules["almond_axol.robot.lift"].resolve_lift_channel = resolve
        modules["almond_axol.cli.can.setup"].iface_up = Mock(return_value=True)
        column = CenterLift()
        with patch.dict(sys.modules, modules):
            await column.open()
        return column, factory, board, resolve

    async def test_uses_robot_configured_speed_and_bus_without_a_motion_command(self):
        column, factory, board, resolve = await self.open_column(650)
        factory.assert_called_once_with("configured-bus", jog_speed=650)
        resolve.assert_called_once_with("configured-bus")
        board.start.assert_awaited_once()
        self.assertIs(column.board, board)
        self.assertEqual(column.jog_speed, 650)
        self.assertEqual(column.maximum_hold_seconds, 3.)

    async def test_smaller_configured_speed_retains_the_three_second_stop(self):
        column, factory, _, _ = await self.open_column(350)
        factory.assert_called_once_with("configured-bus", jog_speed=350)
        self.assertEqual(column.maximum_hold_seconds, 3.)
        column, _, _, _ = await self.open_column(50)
        self.assertEqual(column.maximum_hold_seconds, 3.)

    async def test_invalid_speed_never_opens_or_enables_a_board(self):
        for speed in (0, -1, True, 650.5, 651):
            with self.subTest(speed=speed):
                column, factory, board, _ = await self.open_column(speed)
                self.assertIsNone(column.board)
                self.assertIn("Configured lift speed", column.unavailable)
                factory.assert_not_called()
                board.start.assert_not_awaited()

    def test_simulation_records_the_requested_direction_and_stops(self):
        column = CenterLift(simulation=True)
        self.assertFalse(column.reading().moving)
        column.raise_held()
        self.assertTrue(column.reading().jog)
        self.assertEqual(column.reading().velocity, 650)
        column.stop()
        self.assertFalse(column.reading().moving)
        self.assertEqual(column.reading().velocity, 0)
