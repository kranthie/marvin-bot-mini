"""Encode seekable, silent site previews from the repository's animated WebPs.

Use Pillow to reconstruct complete frames, including partial updates. Keep
the originals available in the gallery and cache only local transcodes.
"""

import hashlib
import subprocess
from pathlib import Path

from imageio_ffmpeg import get_ffmpeg_exe
from PIL import Image, ImageSequence

SITE = Path(__file__).resolve().parents[1]
MEDIA = SITE.parent / "docs" / "media"
CACHE = SITE / ".clips"


def encode(source: Path) -> int:
    digest = hashlib.sha256(source.read_bytes()).hexdigest()
    target = CACHE / f"{digest}.mp4"
    if target.is_file() and target.stat().st_mtime >= Path(__file__).stat().st_mtime:
        return 0
    with Image.open(source) as image:
        if not image.is_animated:
            return 0
        # WebP stores frame durations in integer milliseconds, e.g. 67/66/67
        # for 15 Hz. Preserve the total clip duration and every source frame.
        image.seek(image.n_frames - 1)
        image.load()
        duration = image.info["timestamp"] + image.info["duration"]
        rate = f"{image.n_frames * 1000}/{duration}"
        pending = target.with_suffix(".tmp.mp4")
        command = [
            get_ffmpeg_exe(),
            "-v",
            "error",
            "-y",
            "-f",
            "rawvideo",
            "-pix_fmt",
            "rgb24",
            "-s",
            f"{image.width}x{image.height}",
            "-r",
            rate,
            "-i",
            "pipe:0",
            "-an",
            "-c:v",
            "libx264",
            "-threads",
            "2",
            "-crf",
            "16",
            "-preset",
            "fast",
            "-pix_fmt",
            "yuv420p",
            "-movflags",
            "+faststart",
            str(pending),
        ]
        with subprocess.Popen(command, stdin=subprocess.PIPE) as encoder:
            for index, frame in enumerate(ImageSequence.Iterator(image)):
                frame.load()
                if abs(frame.info["timestamp"] - index * duration / image.n_frames) > 1:
                    raise ValueError(f"{source} needs variable frame timing")
                encoder.stdin.write(frame.convert("RGB").tobytes())
        if encoder.returncode:
            raise subprocess.CalledProcessError(encoder.returncode, command)
        pending.replace(target)
        return image.n_frames


if __name__ == "__main__":
    CACHE.mkdir(exist_ok=True)
    frames = sum(encode(source) for source in sorted(MEDIA.rglob("*.webp")))
    print(f"Encoded {frames} new frames for the site")
