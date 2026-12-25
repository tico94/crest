"""Blender renders of estimation results.

- `crest.blender.scene`: `scene.json` from crest_estimate outputs (all geometry, errors, colors, camera);
- `crest.blender.blender_script`: the script Blender runs (procedural scene, render, geometry dump);
- `crest.blender.driver`: Blender lookup, script execution, colorbar and label compositing;
- `render`: the three steps for `crest render`.
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import List, Optional, Sequence, Union

from crest.blender import driver
from crest.blender.scene import VARIANTS, build_scene, write_scene

PathLike = Union[str, Path]


def notes_for(scene: dict) -> List[str]:
    out = []
    if scene["source"]["data_mode"] == "experimental":
        if scene["coloring"]["mode"] == "continuous":
            out.append("Errors are measured at the disks; colors between disks are interpolated linearly in s (display only).")
        else:
            out.append("Section colors: mean of the two disk errors bounding each section (errors are measured at the disks).")
        out.append("Ground truth: measured disk centers and a smooth curve through them; disk orientations follow the curve (display only).")
    elif scene["coloring"]["mode"] == "section":
        out.append("Section colors: mean error of the GT samples between consecutive disks.")
    return out


def render(results: Sequence[PathLike], out_dir: PathLike, name: Optional[str] = None, blender: Optional[PathLike] = None,
           bpy_python: Optional[PathLike] = None, device: str = "auto", save_blend: bool = False,
           scene_only: bool = False, dump: bool = False, notes: bool = True, **scene_kwargs) -> dict:
    """Build scene.json, run Blender, composite; returns a summary with the written files."""
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    scene = build_scene(results, **scene_kwargs)
    if name is None:
        src = scene["source"]
        rid = src["run_ids"][0] if scene["mode"] == "single" else "batch"
        meth = "_".join(src["methods"]) if len(src["methods"]) <= 2 else f"{len(src['methods'])}methods"
        name = f"render_{scene['mode']}_r{rid}_{meth}_{scene['visual']['variant']}_{scene['lighting']['preset']}"
        if scene["render"]["preview"]:
            name += "_preview"
    sp = write_scene(scene, out_dir / f"{name}.scene.json")
    summary = {"scene": str(sp), "image": None, "raw": None}
    if scene_only:
        return summary
    ex = driver.find(blender, bpy_python)
    raw = out_dir / f"{name}.raw.png"
    res = driver.run_script(ex, sp, raw, out_dir / f"{name}.result.json",
                            dump=(out_dir / f"{name}.dump.json") if dump else None,
                            save_blend=(out_dir / f"{name}.blend") if save_blend else None,
                            device=device, log=out_dir / f"{name}.log")
    img = driver.composite(scene, raw, out_dir / f"{name}.png", notes_for(scene) if notes else None)
    summary.update({"image": str(img), "raw": str(raw), "result": res, "executor": ex.kind, "blender": str(ex.path)})
    (out_dir / f"{name}.result.json").write_text(json.dumps(dict(res, executor=ex.kind, blender_path=str(ex.path),
                                                                 composited=str(img)), indent=1))
    return summary


__all__ = ["VARIANTS", "build_scene", "write_scene", "render", "driver", "notes_for"]
