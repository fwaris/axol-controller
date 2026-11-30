import asyncio
import sys
import unittest
from pathlib import Path
from unittest.mock import AsyncMock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from quic_bridge import Lane


class BulkReceiptTests(unittest.IsolatedAsyncioTestCase):
    async def test_each_dequeued_bulk_fragment_releases_one_credit(self):
        transmit = AsyncMock()
        lane = Lane("bulk", 38000, transmit, asyncio.Event())
        for part in (b"first", b"next"):
            lane.incoming.put_nowait(part)
        transmit.assert_not_awaited()
        for i, part in enumerate((b"first", b"next"), 1):
            self.assertEqual(part, await lane.next_fragment())
            self.assertEqual(i, transmit.await_count)
            transmit.assert_awaited_with(10, bytes([0xAC]))

    async def test_expired_task_socket_does_not_end_bulk_dispatch(self):
        from uuid import uuid4
        from websockets.exceptions import ConnectionClosedOK
        from rtc_wire import encode

        lane = Lane("bulk", 38000, AsyncMock(), asyncio.Event())
        expired, following = str(uuid4()), str(uuid4())
        closed_socket = AsyncMock()
        closed_socket.send.side_effect = ConnectionClosedOK(None, None)
        next_socket = AsyncMock()
        lane.streams[expired] = ("/task-plan", closed_socket)
        lane.streams[following] = ("/task-plan", next_socket)
        next_socket.send.side_effect = lambda _: lane.stopped.set()
        for stream in (expired, following):
            for part in encode(stream, 1, 2, b"chunk", True):
                lane.incoming.put_nowait(part)
        await asyncio.wait_for(lane.dispatch(), 1)
        next_socket.send.assert_awaited_once_with(b"chunk")

    async def test_other_lanes_do_not_grant_bulk_credit(self):
        transmit = AsyncMock()
        for purpose in ("control", "media"):
            lane = Lane(purpose, 38000, transmit, asyncio.Event())
            lane.incoming.put_nowait(b"data")
            self.assertEqual(b"data", await lane.next_fragment())
        transmit.assert_not_awaited()
