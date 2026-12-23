"""Joins the clips in media/footage/ into the film: media/diy-motor-v1.0-video.mp4, with a short fade between scenes."""
import subprocess

from film_motor import OUT, ROOT, ffmpeg

# clip, and how much faster than recorded
ORDER = [("title", 1), ("specs", 1.15), ("magnetics", 1), ("exploded", 1), ("assembly", 1), ("cutaway", 1), ("board", 1), ("review", 1), ("swap", 1), ("speed", 1), ("lift", 1), ("results", 1), ("end", 1)]
FADE = .5
FILM = ROOT / "media/diy-motor-v1.0-video.mp4"


def seconds(f):
    probe = ffmpeg().replace("ffmpeg.exe", "ffprobe.exe") if ffmpeg().endswith(".exe") else "ffprobe"
    return float(subprocess.run([probe, "-v", "error", "-show_entries", "format=duration", "-of", "csv=p=0", str(f)], check=True, capture_output=True, text=True).stdout)


if __name__ == "__main__":
    cmd, chain, long = [ffmpeg(), "-v", "error", "-y"], [], []
    for i, (name, fast) in enumerate(ORDER):
        f = OUT / f"{name}.mp4"
        cmd += ["-i", str(f)]
        chain.append(f"[{i}:v]setpts=(PTS-STARTPTS)/{fast},fps=30,format=yuv420p,settb=1/30[c{i}]")
        long.append(seconds(f) / fast)
    last, at = "c0", long[0]
    for i in range(1, len(ORDER)):
        chain.append(f"[{last}][c{i}]xfade=transition=fade:duration={FADE}:offset={at - FADE:.3f}[x{i}]")
        last, at = f"x{i}", at + long[i] - FADE
    chain.append(f"[{last}]fade=t=out:st={at - .6:.3f}:d=0.6:color=0xf4f0ea[v]")
    subprocess.run([*cmd, "-filter_complex", ";".join(chain), "-map", "[v]", "-c:v", "libx264", "-preset", "medium", "-crf", "19", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(FILM)], check=True)
    print(FILM.name, "%.1f s, %.1f MB" % (seconds(FILM), FILM.stat().st_size / 1e6))
