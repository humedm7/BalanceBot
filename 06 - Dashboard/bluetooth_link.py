"""A Bluetooth LE connection for the BalanceBot dashboard on the Mac."""

import asyncio
from collections import deque
import secrets
import struct
import threading
import time

from mini_p5_usb import parse_telemetry

SERVICE = "22840160-0416-48b9-8d20-9b16786ac219"
TELEMETRY = "22840161-0416-48b9-8d20-9b16786ac219"
COMMAND = "22840162-0416-48b9-8d20-9b16786ac219"
FILE_DATA = "22840164-0416-48b9-8d20-9b16786ac219"
RESPONSE = "22840163-0416-48b9-8d20-9b16786ac219"


class BluetoothLink:
    def __init__(self):
        self.rows = deque(maxlen=6000)
        self.events = deque(maxlen=100)
        self.finished = threading.Event()
        self.ready = threading.Event()
        self.failed = None
        self.burst_enabled = False
        self.file_sink = None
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
            from bleak.exc import BleakError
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
            if client.services.get_characteristic(FILE_DATA):
                try:
                    await client.start_notify(FILE_DATA, self.receive_file)
                    self.burst_enabled = True
                except (BleakError, RuntimeError):
                    pass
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

    def receive_file(self, _characteristic, packet):
        if self.file_sink and len(packet) > 8:
            self.file_sink(*struct.unpack_from("<II", packet), packet[8:])

    async def burst(self, run_id, offset, size):
        token = secrets.randbits(32)
        data = bytearray()
        ready = asyncio.Event()
        count = min(2048, size - offset)

        def append(packet_token, position, chunk):
            if packet_token == token and position == offset + len(data) and len(data) + len(chunk) <= count:
                data.extend(chunk)
                if len(data) == count:
                    ready.set()

        self.file_sink = append
        try:
            async with self.access:
                if self.rows and self.rows[-1]["mode"] != "idle":
                    return b""
                message = f"{token:08x} log burst {run_id} {offset}"
                await self.client.write_gatt_char(COMMAND, message.encode("ascii"), response=True)
            deadline = self.loop.time() + .6
            while not ready.is_set() and self.loop.time() < deadline:
                if self.finished.is_set() or not self.client.is_connected or self.rows[-1]["mode"] != "idle":
                    break
                try:
                    await asyncio.wait_for(ready.wait(), .06)
                except TimeoutError:
                    pass
            return bytes(data)
        finally:
            self.file_sink = None

    def read_burst(self, run_id, offset, size):
        future = asyncio.run_coroutine_threadsafe(self.burst(run_id, offset, size), self.loop)
        try:
            return future.result(timeout=2)
        except Exception as error:
            future.cancel()
            raise RuntimeError(f"Bluetooth file read failed: {error}") from error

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
