"""Sync the shared run library independently of USB and Bluetooth I/O."""

import argparse
from collections import deque
import csv
import getpass
import hashlib
import io
import json
import os
import re
import struct
import tempfile
import threading
from pathlib import Path
from urllib.request import HTTPRedirectHandler, Request, build_opener

import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "03 - Bench Tests" / "Balance Tuning"))
from mini_p5_usb import FIELDS, save_run

SITE = "https://balancebot-mini-p5-control.humedm.chatgpt.site"
TOKEN = Path.home() / "Library" / "Application Support" / "BalanceBot" / "site-token"
RUN_ID = re.compile(r"[0-9a-f]{16}")
KINDS = {"raw": "run.bbr", "live": "live.csv", "trial": "trial.csv"}


class NoRedirect(HTTPRedirectHandler):
    def redirect_request(self, *_args, **_kwargs):
        return None  # Keep the Site service credential on this origin.


def configure():
    token = getpass.getpass("Private Site service credential: ").strip()
    if not token or any(c.isspace() for c in token):
        raise ValueError("Invalid Site credential")
    TOKEN.parent.mkdir(parents=True, exist_ok=True)
    fd = os.open(TOKEN, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
    with os.fdopen(fd, "w") as file:
        os.fchmod(file.fileno(), 0o600)
        file.write(token + "\n")


def live_tail(path):
    with path.open(newline="") as file:
        rows = csv.DictReader(file)
        recent = deque(maxlen=6000)
        last = -1
        for row in rows:
            elapsed = float(row["run_elapsed_us"])
            if elapsed > last and row.get("mode") == "armed":
                recent.append(row)
                last = elapsed
        while recent and float(recent[0]["run_elapsed_us"]) < last - 30_000_000:
            recent.popleft()
    if not recent:
        return b""
    output = io.StringIO(newline="")
    writer = csv.DictWriter(output, FIELDS)
    writer.writeheader()
    writer.writerows(recent)
    return output.getvalue().encode()


def archive_file(path, data):
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as tmp:
        staging = Path(tmp.name)
        tmp.write(data)
        tmp.flush()
        os.fsync(tmp.fileno())
    try:
        staging.replace(path)
    finally:
        staging.unlink(missing_ok=True)


def fingerprint(data):
    return hashlib.sha256(data).hexdigest()


class CloudArchive:
    def __init__(self, root, stop):
        self.root = root
        self.stop = stop
        self.wake = threading.Event()
        self.opener = build_opener(NoRedirect())
        self.status = ""
        self.cache = {}
        self.superseded = {}
        self.worker = threading.Thread(target=self.run, daemon=True)

    def send(self, route="", data=None, date=None):
        headers = {"OAI-Sites-Authorization": "Bearer " + self.token}
        if date is not None:
            headers["X-BalanceBot-Captured-Ms"] = str(date)
            headers["Content-Type"] = "application/octet-stream"
        request = Request(f"{SITE}/api/cloud/runs{route}", data=data, headers=headers,
                          method="PUT" if data is not None else "GET")
        with self.opener.open(request, timeout=6) as response:
            if date is None and response.headers.get_content_type() == "text/html":
                raise ValueError("Invalid response from private Site")
            return response.read(8_000_001)

    def candidate(self, path, variant):
        stamp = path.stat()
        key = (variant, path)
        info = self.cache.get(key)
        if info and info[:2] == (stamp.st_mtime_ns, stamp.st_size):
            return info[2], None, stamp.st_mtime_ns // 1_000_000
        data = live_tail(path) if variant == "live" else path.read_bytes()
        digest = fingerprint(data)
        self.cache[key] = (stamp.st_mtime_ns, stamp.st_size, digest)
        return digest, data, stamp.st_mtime_ns // 1_000_000

    def local_files(self):
        for folder in self.root.iterdir():
            if not RUN_ID.fullmatch(folder.name) or not folder.is_dir() or folder.is_symlink():
                continue
            for variant, filename in KINDS.items():
                path = folder / filename
                if path.is_file() and not path.is_symlink():
                    yield (folder.name, variant, path)
        for path in (self.root / "USB Trials").glob("*-usb-trial.csv"):
            if path.is_file() and not path.is_symlink():
                digest, _, _ = self.candidate(path, "trial")
                yield (digest[:16], "trial", path)

    def sync(self, *, upload=True):
        catalog = {(row["id"], row["variant"]):row for row in json.loads(self.send())}
        local = set()
        failed = False
        for identifier, variant, path in self.local_files():
            if self.stop.is_set():
                return
            local.add((identifier, variant))
            if not upload:
                continue
            try:
                digest, data, date = self.candidate(path, variant)
                prior = catalog.get((identifier, variant), {})
                if prior.get("digest") != digest and self.superseded.get((identifier, variant)) != digest:
                    if data is None:
                        data = live_tail(path) if variant == "live" else path.read_bytes()
                    if data:
                        reply = json.loads(self.send(f"/{identifier}/{variant}", data, date))
                        if reply["digest"] != fingerprint(data):
                            self.superseded[(identifier, variant)] = digest
                if prior.get("digest") == digest:
                    self.superseded.pop((identifier, variant), None)
            except (OSError, ValueError, KeyError):
                failed = True
        for (identifier, variant), row in catalog.items():
            if self.stop.is_set():
                return
            if not RUN_ID.fullmatch(identifier) or variant not in KINDS or (identifier, variant) in local:
                continue
            folder = self.root / identifier
            if folder.is_symlink():
                continue
            filename = "site-live.csv" if variant == "live" else KINDS[variant]
            path = folder / filename
            try:
                if path.is_file() and fingerprint(path.read_bytes()) == row["digest"]:
                    continue
                data = self.send(f"/{identifier}/{variant}")
                if fingerprint(data) != row["digest"]:
                    raise ValueError("Cloud recording checksum failed")
                folder.mkdir(exist_ok=True)
                if variant == "raw":
                    save_run(folder, data, struct.unpack_from("<I", data, len(data)-4)[0])
                else:
                    archive_file(path, data)
                os.utime(path, (row["date"], row["date"]))
                if variant == "raw":
                    os.utime(folder / "telemetry.csv", (row["date"], row["date"]))
            except (OSError, ValueError, KeyError, struct.error):
                failed = True
        self.status = "Some runs could not sync · local copies kept" if failed else "Shared library up to date"

    def run(self):
        while not self.stop.is_set():
            try:
                self.token = TOKEN.read_text().strip()
                if not self.token:
                    raise FileNotFoundError
                self.sync()
            except FileNotFoundError:
                self.status = "Shared library setup needed on this Mac"
            except (OSError, ValueError, TypeError, KeyError):
                self.status = "Shared library offline · Mac keeps its copies"
            self.wake.wait(6)
            self.wake.clear()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    actions = parser.add_mutually_exclusive_group(required=True)
    actions.add_argument("--configure", action="store_true")
    actions.add_argument("--pull", type=Path, metavar="RUN_DIRECTORY", help="Download shared recordings once")
    args = parser.parse_args()
    if args.configure:
        configure()
    else:
        args.pull.mkdir(parents=True, exist_ok=True)
        archive = CloudArchive(args.pull, threading.Event())
        archive.token = TOKEN.read_text().strip()
        if not archive.token:
            parser.error("Configure the private Site credential first")
        archive.sync(upload=False)
        print(archive.status)
        if archive.status != "Shared library up to date":
            raise SystemExit(1)
