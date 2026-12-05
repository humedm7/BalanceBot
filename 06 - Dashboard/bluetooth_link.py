"""A Bluetooth LE connection for the BalanceBot dashboard on the Mac."""

import asyncio
from collections import deque
import secrets
import threading
import time

from mini_p5_usb import parse_telemetry

SERVICE = "22840160-0416-48b9-8d20-9b16786ac219"
TELEMETRY = "22840161-0416-48b9-8d20-9b16786ac219"
COMMAND = "22840162-0416-48b9-8d20-9b16786ac219"
RESPONSE = "22840163-0416-48b9-8d20-9b16786ac219"


class BluetoothLink:
    def __init__(self):
        self.rows = deque(maxlen=6000)
        self.events = deque(maxlen=100)
        self.finished = threading.Event()
        self.ready = threading.Event()
        self.failed = None
        self.worker = threading.Thread(target=self.run, daemon=True)
        self.worker.start()

    def run(self):
        try:
            asyncio.run(self.connect())
        except Exception as error:
            self.failed = error
        finally:
            self.finished.set()
            self.ready.set()

    async def connect(self):
        try:
            from bleak import BleakClient, BleakScanner
        except ImportError as error:
            raise RuntimeError("Install the dashboard's Bluetooth requirements first") from error
        self.loop = asyncio.get_running_loop()
        devices = await BleakScanner.discover(timeout=3, service_uuids=[SERVICE])
        if not devices:
            raise RuntimeError("No BalanceBot found over Bluetooth")
        if len(devices) > 1:
            raise RuntimeError("More than one BalanceBot found. Leave only the intended robot powered.")
        if self.finished.is_set():
            return
        async with BleakClient(devices[0], timeout=30) as client:
            self.client = client
            self.access = asyncio.Lock()
            previous = None
            while client.is_connected and not self.finished.is_set():
                async with self.access:
                    raw = await client.read_gatt_char(TELEMETRY)
                line = raw.decode("ascii").strip()
                if line.startswith("T "):
                    row = parse_telemetry(line[2:])
                    if row is not None and row["time_us"] != previous:
                        self.rows.append(row)
                        previous = row["time_us"]
                        self.ready.set()
                await asyncio.sleep(.1)

    async def request(self, command, seconds):
        token = secrets.token_hex(4)
        async with self.access:
            await self.client.write_gatt_char(COMMAND, f"{token} {command}".encode("ascii"), response=True)
            deadline = self.loop.time() + seconds
            while self.client.is_connected and self.loop.time() < deadline:
                response = (await self.client.read_gatt_char(RESPONSE)).decode("ascii").strip()
                if response.startswith(f"{token} E "):
                    return response[11:]
                await asyncio.sleep(.015)
        raise RuntimeError(f"No Bluetooth response to {command!r}")

    def command(self, command, response=None, seconds=3):
        self.wait(0)
        if not self.ready.is_set():
            raise RuntimeError("Bluetooth is still connecting")
        future = asyncio.run_coroutine_threadsafe(self.request(command, seconds), self.loop)
        try:
            answer = future.result(timeout=seconds + 2)
        except TimeoutError as error:
            future.cancel()
            raise RuntimeError(f"Bluetooth request timed out: {command}") from error
        except Exception as error:
            raise RuntimeError(f"Bluetooth request failed: {error}") from error
        if response and not answer.startswith(response) and not answer.startswith(("REJECT", "FAULT")):
            raise RuntimeError(f"Unexpected Bluetooth response: {answer}")
        return answer

    def wait(self, seconds):
        if self.finished.wait(seconds):
            raise RuntimeError(f"Bluetooth disconnected: {self.failed or 'link closed'}")

    def latest(self):
        if not self.rows:
            raise RuntimeError("No Bluetooth telemetry")
        return self.rows[-1]

    def close(self):
        self.finished.set()
        self.worker.join(timeout=4)
