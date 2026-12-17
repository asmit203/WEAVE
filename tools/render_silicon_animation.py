# SPDX-License-Identifier: Apache-2.0
"""Render an exploded view and macro flyover from the WEAVE routed GDS.

Run with KLayout's Python modules, Pillow, and FFmpeg (or imageio-ffmpeg):
    python tools/render_silicon_animation.py /path/to/weave.gds docs/weave-silicon.mp4
"""

import argparse
import math
import shutil
import subprocess
from functools import lru_cache
from pathlib import Path
from tempfile import TemporaryDirectory

import klayout.db as db
import klayout.lay as lay
from PIL import Image, ImageChops, ImageDraw, ImageFont


SIZE = (1920, 1080)
FPS, SECONDS = 30, 5
# IHP SG13CMOS5L drawing-purpose layers, bottom to top.
METALS = (
    (8, "M1", (14, 47, 81)),
    (10, "M2", (20, 74, 96)),
    (30, "M3", (90, 58, 28)),
    (50, "M4", (126, 91, 53)),
)
MACROS = {
    "RM_IHPSG13_1P_1024x16_c2_bm_bist": ("Instruction SRAM", "1024 × 16"),
    "RM_IHPSG13_1P_512x32_c2_bm_bist": ("Packet buffer SRAM", "512 × 32"),
}


def load_layout(gds):
    view = lay.LayoutView()
    for key, value in {"background-color": "#000000", "grid-visible": "false",
                       "text-visible": "false", "cell-box-visible": "false"}.items():
        view.set_config(key, value)
    view.load_layout(str(gds), True)
    view.max_hier()
    cell = view.active_cellview().cell
    return view, cell, cell.dbbox()


def rasterize(view, bounds, directory):
    width = 3456
    height = round(width * bounds.height() / bounds.width())
    layers = []
    for number, _, color in METALS:
        position = view.begin_layers()
        found = False
        while not position.at_end():
            layer = position.current()
            selected = layer.source_layer == number and layer.source_datatype == 0
            found |= selected
            layer.visible = selected
            layer.dither_pattern = 0
            layer.fill_color = 0xFFFFFF
            layer.frame_color = 0xFFFFFF
            view.set_layer_properties(position, layer)
            position.next()
        if not found:
            raise ValueError(f"Missing routing layer {number}/0 in input GDS")

        mask_file = directory / f"{number}.png"
        view.save_image_with_options(str(mask_file), width, height, 0, 2, 0, bounds, False)
        with Image.open(mask_file) as raw:
            mask = raw.convert("L")
        if not mask.getbbox():
            raise ValueError(f"Routing layer {number}/0 rendered empty")
        surface = Image.new("RGB", mask.size, color)
        layers.append(Image.composite(surface, Image.new("RGB", mask.size), mask))
    return layers


def ease(value):
    value = min(1, max(0, value))
    return value * value * (3 - 2 * value)


def make_background():
    image = Image.new("RGB", SIZE)
    draw = ImageDraw.Draw(image)
    for y in range(SIZE[1]):
        weight = math.sin(math.pi * y / SIZE[1])
        draw.line((0, y, SIZE[0], y), fill=(7 + int(8 * weight), 12 + int(9 * weight),
                                            19 + int(12 * weight)))
    return image


def transform(image, origin, width, height, shear):
    """Map image coordinates to a sheared rectangle in the output frame."""
    x, y = origin
    sx = image.width / width
    sy = image.height / height
    inverse = (sx, -shear * sx / height, (-x + shear * y / height) * sx, 0, sy, -y * sy)
    return image.transform(SIZE, Image.Transform.AFFINE, inverse, Image.Resampling.BICUBIC)


@lru_cache
def face(directory, size, style):
    filename = {"title": "DejaVuSans-Bold.ttf", "mono": "DejaVuSansMono.ttf",
                "body": "DejaVuSans.ttf"}[style]
    return ImageFont.truetype(str(directory / filename), size)


def scene(background, layers, complete, bounds, macros, font_dir, time):
    separation = 1 - ease((time - 0.38) / 1.57)
    zoom = ease((time - 1.93) / 1.08) * (1 - ease((time - 3.0) / 0.92))
    width = (1490 - 120 * separation) * (1 + 0.61 * zoom)
    height = width * bounds.height() / bounds.width() * (1 - 0.33 * separation)
    shear = -165 * separation
    origin = ((SIZE[0] - width - shear) / 2 + 530 * zoom,
              (SIZE[1] - height) / 2 + 24 + 125 * zoom + 81 * separation)

    def point(u, v, lift=0):
        return (origin[0] + u * width + v * shear,
                origin[1] + v * height - lift)

    corners = [point(0, 0), point(1, 0), point(1, 1), point(0, 1)]
    frame = background.copy()
    draw = ImageDraw.Draw(frame)
    depth = 13 + 16 * separation
    for first, second, tint in ((1, 2, "#122336"), (2, 3, "#1b3746"), (3, 0, "#10202e")):
        a, b = corners[first], corners[second]
        draw.polygon((a, b, (b[0], b[1] + depth), (a[0], a[1] + depth)), fill=tint)
    draw.polygon(corners, fill="#102331", outline="#254c5b", width=2)

    if separation > 0:
        for index, layer in enumerate(layers):
            lift = index * 69 * separation
            frame = ImageChops.add(frame, transform(layer, (origin[0], origin[1] - lift),
                                                    width, height, shear))
    else:
        frame = ImageChops.add(frame, transform(complete, origin, width, height, shear))

    # Keep the layout inside the viewport as the camera moves closer.
    for top, bottom in ((0, 217), (980, SIZE[1])):
        patch = (0, top, SIZE[0], bottom)
        frame.paste(background.crop(patch), patch)

    draw = ImageDraw.Draw(frame)

    def label(xy, text, size, fill, style, anchor="lt"):
        draw.text(xy, text, fill=fill, font=face(font_dir, size, style), anchor=anchor,
                  stroke_width=1, stroke_fill="#0b1420")

    label((89, 71), "WEAVE", 74, "#edf6ff", "title")
    label((93, 161), "Routed silicon layout", 29, "#a8c7d9", "body")
    label((1828, 93), "IHP SG13CMOS5L", 22, "#c1d7e4", "mono", "rt")
    label((1828, 131), f"{bounds.width():.2f} × {bounds.height():.2f} µm",
          21, "#8daebe", "mono", "rt")

    if separation > 0.55:
        for index, (_, name, color) in enumerate(METALS):
            x, y = point(1, 0, index * 69 * separation)
            accent = tuple(min(255, component + 85) for component in color)
            draw.line((x + 6, y, x + 42, y), fill=accent, width=2)
            label((x + 50, y), name, 24, accent, "mono", "lm")

    if 2.12 < time < 3.54:
        selected = macros[:1]
        fade = ease((time - 2.12) / 0.33) * (1 - ease((time - 3.26) / 0.28))
    elif time > 3.86:
        selected = macros
        fade = ease((time - 3.86) / 0.28)
    else:
        selected, fade = (), 0

    overlay = Image.new("RGBA", SIZE)
    marks = ImageDraw.Draw(overlay)
    for area, title, capacity in selected:
        a = point((area.left - bounds.left) / bounds.width(),
                  (bounds.top - area.top) / bounds.height())
        b = point((area.right - bounds.left) / bounds.width(),
                  (bounds.top - area.bottom) / bounds.height())
        opacity = round(255 * fade)
        border = (119, 228, 220, opacity)
        if b[1] <= 980:
            marks.rectangle((*a, *b), outline=border, width=3)
        else:
            marks.line(((a[0], 980), a, (b[0], a[1]), (b[0], 980)), fill=border, width=3)
        x = a[0] + 8
        y = b[1] + 31
        if y > 934:
            y = a[1] - 73
        leader_end = y - 6 if y > b[1] else y + 58
        anchor_y = b[1] if y > b[1] else a[1]
        marks.line((x, anchor_y, x, leader_end), fill=border, width=2)
        marks.rounded_rectangle((x, y, x + 330, y + 67), 7, fill=(8, 16, 26, round(224 * fade)))
        marks.text((x + 12, y + 8), title, font=face(font_dir, 24, "title"),
                   fill=(226, 249, 249, opacity))
        marks.text((x + 12, y + 39), capacity, font=face(font_dir, 18, "mono"), fill=border)
    frame.paste(overlay, (0, 0), overlay)

    draw = ImageDraw.Draw(frame)
    draw.line((91, 1001, 1829, 1001), fill="#294257", width=1)
    label((92, 1031), "GDS RENDER", 20, "#a8c7d9", "mono")
    for index, (_, name, color) in enumerate(METALS):
        x = 1493 + 95 * index
        draw.rectangle((x, 1033, x + 18, 1045), fill=color)
        label((x + 27, 1031), name, 20, "#acbdcd", "mono")
    return frame


def main():
    args = argparse.ArgumentParser(description=__doc__)
    args.add_argument("gds", type=Path)
    args.add_argument("output", type=Path)
    args.add_argument("--font-dir", type=Path, default=Path("/usr/share/fonts/truetype/dejavu"))
    options = args.parse_args()

    view, cell, bounds = load_layout(options.gds)
    macros = [(inst.dbbox(), *MACROS[inst.cell.name]) for inst in cell.each_inst()
              if inst.cell.name in MACROS]
    macros.sort(key=lambda item: item[0].left)
    if len(macros) != len(MACROS):
        raise ValueError("Expected instruction and packet buffer SRAM instances in the top cell")
    with TemporaryDirectory() as temp:
        layers = rasterize(view, bounds, Path(temp))
    complete = Image.new("RGB", layers[0].size)
    for layer in layers:
        complete = ImageChops.add(complete, layer)
    encoder = shutil.which("ffmpeg")
    if encoder is None:
        import imageio_ffmpeg
        encoder = imageio_ffmpeg.get_ffmpeg_exe()
    options.output.parent.mkdir(parents=True, exist_ok=True)
    command = [encoder, "-y", "-loglevel", "error", "-f", "rawvideo", "-pixel_format", "rgb24",
               "-video_size", f"{SIZE[0]}x{SIZE[1]}", "-framerate", str(FPS), "-i", "-",
               "-an", "-c:v", "libx264", "-crf", "21", "-maxrate", "18M", "-bufsize", "24M",
               "-pix_fmt", "yuv420p",
               "-movflags", "+faststart", str(options.output)]
    background = make_background()
    with subprocess.Popen(command, stdin=subprocess.PIPE) as process:
        with process.stdin as pipe:
            for index in range(FPS * SECONDS):
                frame = scene(background, layers, complete, bounds, macros, options.font_dir, index / FPS)
                pipe.write(frame.tobytes())
        if process.wait():
            raise SystemExit("FFmpeg failed to encode the silicon animation")


if __name__ == "__main__":
    main()
