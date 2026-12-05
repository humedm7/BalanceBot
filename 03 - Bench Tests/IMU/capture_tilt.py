"""Collect the six-axis data for a chat-cued tilt test."""
from pathlib import Path

from run_capture import main


if __name__ == "__main__":
    # A tilt test uses the verified 30-second fresh-sample capture. Movement
    # cues come from the operator or chat, so capture firmware is shared.
    main(Path(__file__).with_name("capture_stationary.py"))
