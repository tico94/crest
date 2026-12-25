"""Locating Blender, running the Blender script, and compositing labels.

Blender is looked up in this order: `--blender PATH`; `$CREST_BLENDER`; `blender` on the PATH; the
macOS application bundles `/Applications/Blender*.app` and `~/Applications/Blender*.app`. The
optional `bpy` route (a Python 3.11 interpreter with `bpy==4.2.*`, never the crest environment) is used when `--bpy-python PATH` or `$CREST_BPY_PYTHON` is given, or when no Blender
application is found and such an interpreter is configured.

After rendering, the colorbar (matplotlib, the colormap and scale of the scene) and the panel labels
are composited onto the image with Pillow; the raw render is kept next to it.
"""

from __future__ import annotations

import glob
import json
import os
import re
import shutil
import subprocess
from dataclasses import dataclass
from pathlib import Path
from typing import List, Optional, Union

import numpy as np

PathLike = Union[str, Path]
SCRIPT = Path(__file__).with_name("blender_script.py")
VERIFIED = "4.2.5 LTS"


class BlenderNotFound(RuntimeError):
    pass


@dataclass
class Executor:
    kind: str                 # "app" or "bpy"
    path: Path
    version: Optional[str] = None

    def command(self, args: List[str]) -> List[str]:
        if self.kind == "app":
            return [str(self.path), "--background", "--factory-startup", "--python-exit-code", "1",
                    "--python", str(SCRIPT), "--"] + args
        return [str(self.path), str(SCRIPT), "--"] + args


def _app_candidates() -> List[Path]:
    out = []
    w = shutil.which("blender")
    if w:
        out.append(Path(w))
    for pat in ("/Applications/Blender*.app/Contents/MacOS/Blender",
                os.path.expanduser("~/Applications/Blender*.app/Contents/MacOS/Blender")):
        out.extend(Path(p) for p in sorted(glob.glob(pat)))
    return out


def app_version(path: PathLike) -> Optional[str]:
    try:
        out = subprocess.run([str(path), "--version"], capture_output=True, text=True, timeout=60).stdout
    except (OSError, subprocess.SubprocessError):
        return None
    m = re.search(r"Blender\s+([0-9][^\n]*)", out)
    return m.group(1).strip() if m else None


def bpy_version(python: PathLike) -> Optional[str]:
    try:
        out = subprocess.run([str(python), "-c", "import bpy; print(bpy.app.version_string)"], capture_output=True,
                             text=True, timeout=120).stdout
    except (OSError, subprocess.SubprocessError):
        return None
    lines = [ln for ln in out.splitlines() if ln.strip()]
    return lines[-1].strip() if lines else None


def find(blender: Optional[PathLike] = None, bpy_python: Optional[PathLike] = None, check_version: bool = True) -> Executor:
    """The Blender to use; raises BlenderNotFound with the places that were searched."""
    if bpy_python or (not blender and os.environ.get("CREST_BPY_PYTHON") and not os.environ.get("CREST_BLENDER")):
        p = Path(bpy_python or os.environ["CREST_BPY_PYTHON"])
        if not p.is_file():
            raise BlenderNotFound(f"bpy interpreter {p} does not exist")
        return Executor("bpy", p, bpy_version(p) if check_version else None)
    cands = [Path(blender)] if blender else ([Path(os.environ["CREST_BLENDER"])] if os.environ.get("CREST_BLENDER")
                                              else _app_candidates())
    for c in cands:
        if c.is_file() and os.access(c, os.X_OK):
            return Executor("app", c, app_version(c) if check_version else None)
    raise BlenderNotFound("Blender not found (searched --blender, $CREST_BLENDER, blender on the PATH, "
                          "/Applications/Blender*.app, ~/Applications/Blender*.app); install Blender 4.2 LTS "
                          f"(verified: {VERIFIED}) or pass --blender PATH, or --bpy-python PATH for a Python 3.11 "
                          "interpreter with bpy==4.2.*")


def run_script(ex: Executor, scene_path: PathLike, out_png: Optional[PathLike], result: PathLike,
               dump: Optional[PathLike] = None, save_blend: Optional[PathLike] = None, device: str = "auto",
               no_render: bool = False, log: Optional[PathLike] = None, timeout: Optional[float] = None) -> dict:
    args = ["--scene", str(scene_path), "--result", str(result), "--device", device]
    if out_png:
        args += ["--out", str(out_png)]
    if dump:
        args += ["--dump", str(dump)]
    if save_blend:
        args += ["--save-blend", str(save_blend)]
    if no_render:
        args.append("--no-render")
    p = subprocess.run(ex.command(args), capture_output=True, text=True, timeout=timeout)
    if log:
        Path(log).write_text(f"$ {' '.join(ex.command(args))}\n{p.stdout}\n--- stderr ---\n{p.stderr}")
    if p.returncode != 0 or not Path(result).is_file():
        tail = "\n".join((p.stdout + "\n" + p.stderr).strip().splitlines()[-25:])
        raise RuntimeError(f"Blender exited with status {p.returncode}:\n{tail}")
    return json.loads(Path(result).read_text())


# --- compositing -------------------------------------------------------------------------------------

def _font(size: int):
    from PIL import ImageFont
    import matplotlib
    ttf = Path(matplotlib.get_data_path()) / "fonts" / "ttf" / "DejaVuSerif.ttf"
    try:
        return ImageFont.truetype(str(ttf), size)
    except OSError:
        return ImageFont.load_default()


def nice_ticks(vmax: float) -> np.ndarray:
    """0 .. vmax in a round step giving 3 to 7 intervals."""
    for step in (0.1, 0.2, 0.25, 0.5, 1, 2, 2.5, 5, 10, 15, 20, 25, 30, 50, 100):
        n = vmax / step
        if abs(n - round(n)) < 1e-9 and 3 <= round(n) <= 7:
            return np.linspace(0.0, vmax, int(round(n)) + 1)
    return np.linspace(0.0, vmax, 5)


def colorbar_image(vmax: float, cmap: str, label: str, height_px: int, dpi: int = 300, suffix_plus: bool = True):
    """A vertical colorbar in the figures' style (serif mathtext), as a Pillow image."""
    import io
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from PIL import Image
    from crest import plotting
    rc = {k: v for k, v in plotting.style(cmap).items() if k != "error_cmap"}
    with plt.rc_context(rc):
        h_in = height_px / dpi
        fig = plt.figure(figsize=(0.9, h_in), dpi=dpi)
        ax = fig.add_axes([0.08, 0.12, 0.22, 0.76])
        norm = matplotlib.colors.Normalize(0.0, vmax)
        cb = fig.colorbar(matplotlib.cm.ScalarMappable(norm=norm, cmap=cmap), cax=ax)
        ticks = nice_ticks(vmax)
        cb.set_ticks(ticks)
        cb.set_ticklabels([f"{t:g}" for t in ticks[:-1]] + [f"{ticks[-1]:g}" + ("+" if suffix_plus else "")])
        cb.set_label(label)
        buf = io.BytesIO()
        fig.savefig(buf, dpi=dpi, transparent=True)
        plt.close(fig)
    buf.seek(0)
    return Image.open(buf).convert("RGBA")


def composite(scene: dict, raw_png: PathLike, out_png: PathLike, notes: Optional[List[str]] = None) -> Path:
    """Colorbar at the right (error colors), method labels above the panels, and notes at the bottom."""
    from PIL import Image, ImageDraw
    from crest.blender.scene import project
    img = Image.open(raw_png).convert("RGBA")
    W, H = img.size
    col = scene["coloring"]
    fs = max(10, int(round(max(min(W, 1.3 * H) * 0.022, 0.014 * W))))
    dpi = fs * 72.0 / 8.0                  # the 8 pt labels of the figure style at fs pixels
    font = _font(fs)
    pad = int(0.02 * W)
    cb = None
    if col["error_colors"]:
        cb = colorbar_image(col["vmax"], col["cmap"], col["label"], int(H * 0.7), dpi=dpi)
    legend = []
    if not col["error_colors"]:
        seen = set()
        for o in scene["objects"]["estimates"]:
            if o["method"] not in seen:
                seen.add(o["method"])
                legend.append((o["label"], tuple(int(round(255 * c)) for c in o["method_color"])))
    lfont = _font(fs)
    probe = ImageDraw.Draw(Image.new("RGB", (1, 1)))
    leg_w = int(max([probe.textlength(t, font=lfont) for t, _ in legend], default=0) + 3.5 * fs) if legend else 0
    extra_w = (cb.width + pad) if cb is not None else (leg_w + pad if legend else 0)
    note_lines = list(notes or [])
    note_h = (fs + 4) * len(note_lines) + (pad if note_lines else 0)
    corner = np.asarray(img)[: max(2, H // 50), : max(2, W // 50)].reshape(-1, 4).mean(axis=0)
    bg = tuple(int(round(x)) for x in corner[:3]) + (255,)          # the render's own background
    if scene["render"]["transparent"]:
        bg = (0, 0, 0, 0)
    edge = np.asarray(img)[:, -max(2, W // 50):].reshape(-1, 4).mean(axis=0)
    light_bg = scene["render"]["transparent"] or sum(edge[:3]) > 3 * 128
    fg = (20, 20, 20, 255) if light_bg else (235, 235, 235, 255)
    canvas = Image.new("RGBA", (W + extra_w, H + note_h), bg)
    if not scene["render"]["transparent"]:
        # extend the render by replicating its right column and bottom row, so that gradient backdrops
        # (studio, dark) continue under the colorbar and the notes without a seam
        a = np.asarray(img)
        ext = np.concatenate([a, np.repeat(a[:, -1:, :], extra_w, axis=1)], axis=1)
        ext = np.concatenate([ext, np.repeat(ext[-1:, :, :], note_h, axis=0)], axis=0)
        canvas = Image.fromarray(ext.astype(np.uint8), "RGBA")
    canvas.paste(img, (0, 0))
    if cb is not None:
        if not light_bg:
            # light text for dark backgrounds: invert the label colors of the matplotlib bar
            arr = np.asarray(cb).copy()
            dark = (arr[..., 3] > 0) & (arr[..., :3].sum(axis=2) < 200) & (np.ptp(arr[..., :3], axis=2) < 30)
            arr[dark, :3] = 235
            cb = Image.fromarray(arr)
        canvas.alpha_composite(cb, (W + pad // 2, (H - cb.height) // 2))
    d = ImageDraw.Draw(canvas)
    for i, (text, rgb) in enumerate(legend):
        y = H // 2 - (len(legend) * (fs + 8)) // 2 + i * (fs + 8)
        x0 = W + pad // 2
        d.line([(x0, y + fs // 2 + 1), (x0 + int(2.2 * fs), y + fs // 2 + 1)], fill=rgb + (255,), width=max(3, fs // 4))
        d.text((x0 + int(2.8 * fs), y), text, fill=fg, font=lfont)
    if len(scene["panels"]) > 1:
        cam = scene["camera"]
        for pan in scene["panels"]:
            pts = [np.asarray(o["points"]) for k in ("estimates", "gt_backbones", "tendons")
                   for o in scene["objects"][k] if o["panel"] == pan["index"]]
            for o in scene["objects"]["disks"]:
                if o["panel"] == pan["index"]:
                    c, Rk, ro = np.asarray(o["center"]), np.asarray(o["rotation"]), o["outer_radius"]
                    ang = np.linspace(0.0, 2.0 * np.pi, 16, endpoint=False)
                    pts.append(c + (ro * np.column_stack([np.cos(ang), np.sin(ang), np.zeros_like(ang)])) @ Rk.T)
            pts += [np.asarray([o["start"], o["end"]]) for o in scene["objects"]["stems"] if o["panel"] == pan["index"]]
            q = project(np.vstack(pts), cam)
            x = float(np.mean([q[:, 0].min(), q[:, 0].max()])) * W
            y = (1.0 - float(q[:, 1].max())) * H - 1.6 * fs
            tw = d.textlength(pan["label"], font=font)
            d.text((x - tw / 2, max(4, y)), pan["label"], fill=fg, font=font)
    for i, line in enumerate(note_lines):
        d.text((pad, H + pad // 2 + i * (fs + 4)), line, fill=fg, font=_font(max(9, int(fs * 0.8))))
    out_png = Path(out_png)
    if scene["render"]["transparent"]:
        canvas.save(out_png)
    else:
        canvas.convert("RGB").save(out_png)
    return out_png
