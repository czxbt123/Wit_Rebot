import asyncio
import json
import threading
from xml.etree import ElementTree as ET

import app


def test_web_urdf_contains_the_configured_camera_mesh():
    root = ET.fromstring(app.web_panthera_urdf())
    camera_link = root.find("./link[@name='camera_link']")
    if not app.accessory_configuration(app.DESCRIPTION)["camera"]["enabled"]:
        assert camera_link is None
        return
    assert camera_link is not None
    assert camera_link.findall("visual")
    assert camera_link.findall("collision")
    joint = root.find("./joint[@name='camera_joint']")
    assert joint is not None
    assert joint.find("child").attrib["link"] == "camera_link"


def test_concurrent_urdf_requests_share_one_expansion(monkeypatch):
    monkeypatch.setattr(app, "urdf_xml", None)
    monkeypatch.setattr(app, "urdf_xml_signature", None)
    monkeypatch.setattr(app, "urdf_lock", asyncio.Lock())
    monkeypatch.setattr(app, "model_signature", lambda _description: (("test", 1, 1),))
    calls = []

    def expand():
        calls.append(threading.get_ident())
        return "<robot/>"

    monkeypatch.setattr(app, "canonical_panthera_urdf", expand)

    async def request_model():
        loop_thread = threading.get_ident()
        responses = await asyncio.gather(*(app.robot_description() for _ in range(8)))
        responses.append(await app.robot_description())
        assert len(calls) == 1
        assert calls[0] != loop_thread
        assert all(ET.fromstring(response.body).tag == "robot" for response in responses)

    asyncio.run(request_model())


def test_stalled_websocket_does_not_slow_other_clients(monkeypatch):
    monkeypatch.setattr(app, "clients", {})
    monkeypatch.setattr(app, "WEBSOCKET_QUEUE_LIMIT", 2)

    class Client:
        def __init__(self, stalled=False):
            self.stalled = stalled
            self.sending = asyncio.Event()
            self.disconnect = asyncio.Event()
            self.messages = asyncio.Queue()
            self.close_code = None

        async def accept(self):
            pass

        async def close(self, code):
            self.close_code = code

        async def send_text(self, payload):
            self.sending.set()
            if self.stalled:
                await self.disconnect.wait()
            await self.messages.put(payload)

        async def receive(self):
            await self.disconnect.wait()
            return {"type": "websocket.disconnect"}

    async def run():
        slow, fast = Client(stalled=True), Client()
        slow_task = asyncio.create_task(app.websocket_endpoint(slow))
        fast_task = asyncio.create_task(app.websocket_endpoint(fast))
        try:
            await asyncio.wait_for(slow.sending.wait(), timeout=1)
            snapshot = await asyncio.wait_for(fast.messages.get(), timeout=1)
            assert json.loads(snapshot)["type"] == "snapshot"
            for index in range(3):
                event = {"type": "error" if index == 2 else "state", "index": index}
                app.broadcast(event)
                delivered = await asyncio.wait_for(fast.messages.get(), timeout=1)
                assert json.loads(delivered) == event
            await asyncio.wait_for(slow_task, timeout=1)
            assert slow.close_code == 1013
        finally:
            slow.disconnect.set()
            fast.disconnect.set()
            await asyncio.gather(slow_task, fast_task, return_exceptions=True)
        assert not app.clients

    asyncio.run(run())


def test_ros_feedback_queue_drops_old_samples_instead_of_lagging():
    async def run():
        queue = asyncio.Queue(maxsize=1)
        app._put_latest(queue, "old")
        app._put_latest(queue, "new")
        assert await queue.get() == "new"

    asyncio.run(run())
