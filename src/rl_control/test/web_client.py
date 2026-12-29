"""假裝一個開著的網頁：連 rosbridge，訂閱狀態、關節、電壓。sim_system.py 的 soak 用。"""
import asyncio
import json
import sys

import websockets


async def main():
    while True:
        try:
            async with websockets.connect(f"ws://127.0.0.1:{sys.argv[1]}", max_size=None) as ws:
                for t in ("/policy/state", "/joint_states", "/battery_voltage", "/motor_timing"):
                    await ws.send(json.dumps(dict(op="subscribe", topic=t)))
                n = 0
                async for _ in ws:
                    n += 1
                    if n % 30000 == 0:
                        print("收到", n, flush=True)
        except OSError:
            await asyncio.sleep(1)

asyncio.run(main())
