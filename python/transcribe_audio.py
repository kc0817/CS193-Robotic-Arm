"""Transcribe a file in audio/ with Whisper and print the text.

Usage (from root folder): uv run python python/transcribe_audio.py recording.mp3
"""

import argparse
from pathlib import Path

AUDIO_DIR = Path(__file__).resolve().parent.parent / "audio"
TINY = "tiny.en"
BASE = "base.en"
SMALL = "small.en"
MODEL_NAME = TINY


def transcribe(path):
    """Return the text spoken in the audio file at path."""
    import whisper  # slow to import, so only load it once the file is known to exist

    model = whisper.load_model(MODEL_NAME)
    # use fp16 (aka 2 bytes) if using a GPU (bc GPU's run much faster w this)
    result = model.transcribe(str(path), fp16=model.device.type == "cuda")
    return result["text"].strip()


def main():
    parser = argparse.ArgumentParser(description="Transcribe a file in the audio folder.")
    parser.add_argument("filename", help="name of a file in the audio folder")
    args = parser.parse_args()

    path = AUDIO_DIR / args.filename
    if not path.is_file():
        parser.error(f"file not found: {path}")

    print(transcribe(path))


if __name__ == "__main__":
    main()
