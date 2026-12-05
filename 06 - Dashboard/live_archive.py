"""Persist received live frames separately from the verified firmware recording."""
import csv
import os
import re
import time
from pathlib import Path

from mini_p5_usb import FIELDS

RUN_ID = re.compile(r"[0-9a-f]{16}")


class LiveArchive:
    def __init__(self, root):
        self.root = root
        self.current = None
        self.file = None
        self.last = -1
        self.flushed = 0

    def add(self, row):
        identifier = row.get("run_id", "")
        if row.get("mode") != "armed" or not RUN_ID.fullmatch(identifier) or identifier == "0000000000000000":
            self.close()
            return
        if identifier != self.current:
            self.close()
            folder = self.root / identifier
            folder.mkdir(exist_ok=True)
            path = folder / "live.csv"
            if path.exists():
                with path.open(newline="") as prior:
                    for old in csv.DictReader(prior):
                        self.last = float(old["run_elapsed_us"])
            self.file = path.open("a", newline="")
            self.current = identifier
            self.writer = csv.DictWriter(self.file, FIELDS, extrasaction="ignore")
            if self.file.tell() == 0:
                self.writer.writeheader()
        if row["run_elapsed_us"] <= self.last:
            return
        self.writer.writerow(row)
        self.last = row["run_elapsed_us"]
        if time.monotonic() - self.flushed >= .5:
            self.flush()

    def flush(self):
        if self.file:
            self.file.flush()
            os.fsync(self.file.fileno())
            self.flushed = time.monotonic()

    def close(self):
        if self.file:
            try:
                self.flush()
            finally:
                self.file.close()
                self.file = None
        self.current = None
        self.last = -1


def read_live(path: Path):
    with path.open(newline="") as file:
        for row in csv.DictReader(file):
            if row.get("mode") == "armed" and row.get("run_elapsed_us"):
                yield row
