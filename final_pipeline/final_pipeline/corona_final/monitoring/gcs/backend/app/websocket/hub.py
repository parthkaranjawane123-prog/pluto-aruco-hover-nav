import asyncio
import json

from fastapi import WebSocket


class Hub:
    def __init__(self):
        self.clients: set[WebSocket] = set()
        self.bridge: WebSocket | None = None

    async def broadcast(self, text: str):
        dead = []
        for ws in list(self.clients):
            try:
                await asyncio.wait_for(ws.send_text(text), timeout=1.0)
            except Exception:
                dead.append(ws)
        for ws in dead:
            self.clients.discard(ws)

    async def send_bridge(self, obj: dict) -> bool:
        if not self.bridge:
            return False
        try:
            await self.bridge.send_text(json.dumps(obj))
            return True
        except Exception:
            return False


HUBS = {"real": Hub(), "sim": Hub(), "gazebo": Hub()}
hub = HUBS["real"]
