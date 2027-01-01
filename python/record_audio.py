"""Record from the default microphone for n seconds and save it as an MP3 in audio/.

Usage (from root folder): uv run python python/record_audio.py 5
"""

import argparse
import math
from datetime import datetime
from pathlib import Path

import sounddevice as sd
import soundfile as sf

SAMPLE_RATE = 16000  # Hz, the rate Whisper expects
AUDIO_DIR = Path(__file__).resolve().parent.parent / "audio"


def positive_seconds(value):
    seconds = float(value)
    if not math.isfinite(seconds) or seconds <= 0:
        raise argparse.ArgumentTypeError("seconds must be a positive number")
    return seconds


def record(seconds):
    """Record mono audio and return it as a 1D float32 array."""
    audio = sd.rec(
        int(seconds * SAMPLE_RATE),
        samplerate=SAMPLE_RATE,
        channels=1,
        dtype="float32",
    )
    sd.wait()
    return audio.flatten()


def save_mp3(audio):
    """Save audio to a timestamped MP3 in AUDIO_DIR and return its path."""
    AUDIO_DIR.mkdir(exist_ok=True)
    path = AUDIO_DIR / f"recording_{datetime.now():%Y%m%d_%H%M%S}.mp3"
    sf.write(path, audio, SAMPLE_RATE, format="MP3")
    return path


def main():
    parser = argparse.ArgumentParser(description="Record microphone audio to an MP3.")
    parser.add_argument("seconds", type=positive_seconds, help="how long to record")
    args = parser.parse_args()

    print(f"Recording for {args.seconds:g} seconds...")
    audio = record(args.seconds)
    print(f"Saved to {save_mp3(audio)}")


if __name__ == "__main__":
    main()
