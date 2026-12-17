# SPDX-License-Identifier: Apache-2.0
"""Render the checked UART RTL trace as a five-second H.264 clip.

From the repository root, with cocotb and Icarus installed:
    (cd test && make COCOTB_TEST_MODULES=uart_animation_trace FST=-none UART_TRACE_OUT=uart.json)
    python tools/render_uart_animation.py test/uart.json docs/weave-uart.mp4

Rendering requires Pillow and either FFmpeg on PATH or imageio-ffmpeg.
Use --font-dir to point to a directory containing DejaVu Sans and Sans Mono.
"""

import argparse
import json
import shutil
import subprocess
from functools import lru_cache
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont


WIDTH, HEIGHT = 1920, 1080
FPS, SECONDS = 30, 5
INK = "#f1f5fa"
MUTED = "#a0b3c7"
GRID = "#293b51"
PANEL = "#0d1b2d"
CYAN = "#68f0d0"
AMBER = "#ffc476"
PLOT_LEFT, BIT_WIDTH = 300, 135
HIGH, LOW = 675, 805
NODES = (
    (116, 296, 540, 466, "TX FIFO", "Queued byte"),
    (726, 296, 1194, 466, "Shift register", "Serializes LSB first"),
    (1380, 296, 1804, 466, "TXD · UO0", "Tiny Tapeout output"),
)


@lru_cache
def font(font_dir, size, style):
    filenames = {"body": "DejaVuSans.ttf", "bold": "DejaVuSans-Bold.ttf",
                 "mono": "DejaVuSansMono.ttf"}
    return ImageFont.truetype(str(font_dir / filenames[style]), size)


def blend(start, end, fraction):
    return tuple(round(a + (b - a) * fraction) for a, b in zip(start, end))


def clamp(value):
    return max(0, min(1, value))


def ease(value):
    value = clamp(value)
    return value * value * (3 - 2 * value)


def background():
    canvas = Image.new("RGB", (WIDTH, HEIGHT))
    draw = ImageDraw.Draw(canvas)
    for y in range(HEIGHT):
        draw.line((0, y, WIDTH, y), fill=blend((19, 35, 55), (7, 15, 27), y / HEIGHT))
    for y in range(36, HEIGHT, 36):
        for x in range(18, WIDTH, 36):
            draw.point((x, y), fill="#3b526a")
    return canvas


def waveform(edges, end_bit):
    """Clip the simulated step plot at the current playhead."""
    points = [(0.0, 1)]
    level = 1
    for bit, next_level in edges:
        if bit > end_bit:
            break
        points.extend(((bit, level), (bit, next_level)))
        level = next_level
    points.append((end_bit, level))
    return [(round(PLOT_LEFT + bit * BIT_WIDTH), HIGH if level else LOW)
            for bit, level in points]


def draw_frame(canvas, font_dir, seconds, trace, edges):
    frame = canvas.copy()
    draw = ImageDraw.Draw(frame)

    def label(x, y, value, size, color=INK, style="body", anchor="lt"):
        draw.text((x, y), value, font=font(font_dir, size, style), fill=color, anchor=anchor)

    # The packet motion explains the datapath. The waveform below uses RTL time.
    position = 328 + 632 * ease(seconds / 0.72) + 632 * ease((seconds - 0.82) / 0.55)
    active = 0 if seconds < 0.55 else 1 if seconds < 1.22 else 2
    end_bit = -0.75 + 11.5 * clamp((seconds - 1.37) / 2.95)
    cursor = round(PLOT_LEFT + end_bit * BIT_WIDTH)

    label(116, 74, "WEAVE", 28, CYAN, "bold")
    label(112, 125, "One byte on the wire", 82, INK, "bold")
    label(116, 230, "UART transmit  /  8 data bits, no parity, 1 stop bit", 28, MUTED)
    draw.rounded_rectangle((1492, 135, 1804, 190), 15, fill="#123640")
    label(1648, 163, "RTL SIMULATION", 23, CYAN, "mono", "mm")

    for x in (540, 1194):
        draw.line((x, 431, x + 186, 431), fill=GRID, width=4)
        draw.polygon(((x + 152, 423), (x + 166, 431), (x + 152, 439)), fill=MUTED)

    for index, (x1, y1, x2, y2, title, detail) in enumerate(NODES):
        color = CYAN if index == active else GRID
        draw.rounded_rectangle((x1, y1, x2, y2), 24, fill=PANEL, outline=color, width=2)
        label(x1 + 30, y1 + 28, title, 34, INK, "bold")
        label(x1 + 30, y1 + 78, detail, 23, MUTED)

    if seconds < 1.37:
        draw.rounded_rectangle((position - 59, 408, position + 59, 454), 13, fill=AMBER)
        label(position, 431, f"0x{trace['byte']:02X}", 24, "#152033", "mono", "mm")
    else:
        level = 1
        for bit, next_level in edges:
            if bit > end_bit:
                break
            level = next_level
        draw.ellipse((1579, 418, 1605, 444), fill=CYAN if level else "#375b69")

    draw.rounded_rectangle((116, 514, 1804, 950), 26, fill=PANEL, outline=GRID, width=2)
    label(154, 550, "TXD waveform", 32, INK, "bold")
    label(1764, 558, f"{trace['bit_period_ps'] / 1000:g} ns / bit   ·   slowed down",
          22, MUTED, "mono", "rt")
    plot_start, plot_end = PLOT_LEFT - 101, PLOT_LEFT + 10 * BIT_WIDTH + 101
    labels = ("START", *(f"D{i}" for i in range(8)), "STOP")
    for bit, symbol in enumerate(labels):
        x = PLOT_LEFT + bit * BIT_WIDTH
        current = bit <= end_bit < bit + 1
        if current:
            draw.rectangle((x, 620, x + BIT_WIDTH, 858), fill="#163640")
        draw.line((x, 620, x, 858), fill=GRID, width=2)
        label(x + BIT_WIDTH / 2, 887, symbol, 22, CYAN if current else MUTED, "mono", "mm")
    draw.line((PLOT_LEFT + 10 * BIT_WIDTH, 620, PLOT_LEFT + 10 * BIT_WIDTH, 858), fill=GRID, width=2)

    for y, level in ((HIGH, "1"), (LOW, "0")):
        draw.line((plot_start, y, plot_end, y), fill=GRID, width=2)
        label(166, y, level, 21, MUTED, "mono", "mm")

    draw.line([(plot_start, HIGH), (PLOT_LEFT, HIGH), *waveform(edges, 10.75)],
              fill="#365666", width=4)
    draw.line((cursor, 620, cursor, 858), fill="#418078", width=2)
    points = ([(plot_start, HIGH), *waveform(edges, end_bit)] if end_bit >= 0
              else [(plot_start, HIGH), (cursor, HIGH)])
    draw.line(points, fill=CYAN, width=6, joint="curve")
    _, end_y = points[-1]
    draw.ellipse((cursor - 6, end_y - 6, cursor + 6, end_y + 6), fill=CYAN)

    label(116, 993, f"PAYLOAD  0x{trace['byte']:02X}", 24, AMBER, "mono")
    if end_bit >= 10:
        label(1804, 993, "FRAME COMPLETE", 24, CYAN, "mono", "rt")
    return frame


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--font-dir", type=Path, default=Path("/usr/share/fonts/truetype/dejavu"))
    args = parser.parse_args()
    trace = json.loads(args.trace.read_text(encoding="utf-8"))
    edges = [(time_ps / trace["bit_period_ps"], level) for time_ps, level in trace["edges_ps"]]
    encoder = shutil.which("ffmpeg")
    if encoder is None:
        import imageio_ffmpeg
        encoder = imageio_ffmpeg.get_ffmpeg_exe()

    args.output.parent.mkdir(parents=True, exist_ok=True)
    canvas = background()
    command = [encoder, "-y", "-loglevel", "error", "-f", "rawvideo", "-pixel_format", "rgb24",
               "-video_size", f"{WIDTH}x{HEIGHT}", "-framerate", str(FPS), "-i", "-",
               "-an", "-c:v", "libx264", "-crf", "17", "-pix_fmt", "yuv420p",
               "-movflags", "+faststart", str(args.output)]
    with subprocess.Popen(command, stdin=subprocess.PIPE) as process:
        with process.stdin as pipe:
            for index in range(FPS * SECONDS):
                frame = draw_frame(canvas, args.font_dir, index / FPS, trace, edges)
                pipe.write(frame.tobytes())
        if process.wait():
            raise SystemExit("FFmpeg failed to encode the animation")


if __name__ == "__main__":
    main()
