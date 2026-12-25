# Blender renders

`crest render` turns estimation results into Blender renders: the full ground-truth (GT) robot of a simulated run (backbone, disks, tendons) or the reconstructed GT of an experimental run (disk centers and display spline), with the estimate drawn as a bare backbone colored by its error.
Defaults: the thick estimate tube with see-through disks, smooth colors, the dark preset.
The experimental robot's dimensions come from `data/exp/uiuc_tdcr/hardware.yaml`; the remaining sizes are visual only and listed below.

## Requirements

- Blender 4.2 LTS. The scripts are written against the 4.2 Python API and verified with Blender 4.2.5 LTS on macOS (Apple Silicon).
  Blender 4.2 LTS reached the end of its support in July 2026; other versions, 5.x in particular (breaking Python API changes in 5.0), are untested, and the Blender script prints a warning for any version other than 4.2.x.
- Lookup order: `--blender PATH`; `$CREST_BLENDER`; `blender` on the PATH; `/Applications/Blender*.app` and `~/Applications/Blender*.app`.
- Optional route: a Python 3.11 interpreter with `bpy==4.2.*` (`--bpy-python PATH` or `$CREST_BPY_PYTHON`), in its own environment, never the `crest` environment (Python 3.13).
  The headless tests also run with `bpy` 4.2.23 on Linux x86_64.
- `crest doctor --versions` reports the Blender found and its version.

## Usage

<!-- docs-test: usage -->
```bash
crest render RESULTS... [--run-id ID ...] [--mode single|batch] [--layout side-by-side|overlay]
             [--preset paper|studio|dark] [--variant thick-estimate|ghost-gt] [--coloring continuous|section]
             [--quantity position|orientation] [--cmap jet] [--vmax auto|N] [--size column|double|hd] [--width PX]
             [--azimuth DEG] [--elevation DEG] [--projection persp|ortho] [--engine cycles|eevee] [--samples N]
             [--transparent] [--hdri PATH] [--view-transform Standard|AgX|Filmic] [--no-markers] [--disks]
             [--preview] [--blender PATH | --bpy-python PATH] [--device auto|cpu] [--out DIR] [--name NAME]
             [--save-blend] [--scene-only]
```

`RESULTS` are run folders (every method of the run) or method folders estimated on the same runs, as for `crest plot`.
Outputs go to `RESULTS/renders/` unless `--out` is given: `<name>.png` (composited), `<name>.raw.png` (Blender's image), `<name>.scene.json`, `<name>.result.json` (Blender version, engine, device, timings, warnings), `<name>.log`, and with `--save-blend` a `.blend` for manual editing.
A run file with `post: {render: true}` renders its first estimated run with every method after the figures.

| Option | Effect |
|---|---|
| `--mode single` (default for one run) | One run: the GT robot and the estimate of each method |
| `--mode batch` (default for several runs) | All selected runs overlaid (as [[Ticozzi2026]](citing.md#ticozzi2026), Fig. 3): thinner GT backbones, error-colored estimates; `--disks` adds disks and tendons |
| `--layout side-by-side` (default) | Several methods: one panel per method, each with a copy of the GT, labeled with the method |
| `--layout overlay` | Several methods in one panel, the estimates in their method colors (legend instead of colorbar) |
| `--variant thick-estimate` (default) | Estimate tube 1.75 times the backbone radius; GT backbone and tendons opaque, disks translucent (alpha 0.6) |
| `--variant ghost-gt` | GT robot semi-transparent (alpha 0.45); estimate at the backbone radius |
| `--coloring continuous` (default) | Per-vertex error colors |
| `--coloring section` | One color per section between consecutive disks (the mean error of the section) |
| `--quantity orientation` | Orientation error (deg), simulated data only |
| `--vmax auto` (default) | Smallest of 0.5, 1, 2, 2.5, 5, 10, 15, 20, ... mm (deg) at or above the largest error shown; values above `vmax` take the top color (`vmax+`) |
| `--preset dark` (default), `paper`, `studio` | Near-black backdrop (the estimate's error color glows faintly, emission 0.35, so that the dark end of the colormap stays visible; markers, measured stems, and tendons light grey); white seamless backdrop; mid-grey backdrop. Three area lights placed relative to the camera |
| `--size double` (default), `column`, `hd` | 2148 px wide (7.16 in at 300 dpi), 1050 px (3.5 in), 1920 x 1080 |
| `--preview` | Half resolution, 32 samples, coarser tubes |
| `--engine cycles` (default), `eevee` | Cycles with a fixed seed (`BLENDER_EEVEE_NEXT` for EEVEE) |
| `--transparent` | Transparent film; the backdrop becomes a shadow catcher |
| `--hdri PATH` | Environment lighting from a user-supplied image (none is bundled) |
| `--scene-only` | Writes `scene.json` without running Blender |

The default view transform is `Standard`, so that the rendered error colors stay close to the colormap of the colorbar; `AgX` and `Filmic` are available.

## Geometry

All geometry is computed in Python (`crest.blender.scene`) and written to `scene.json` (schema `crest/scene/v1`; meters, backbone tangent along local $+z$, rotations row-major, colors sRGB).
The Blender script (`crest/blender/blender_script.py`) only builds and renders it, so the geometry is tested without Blender.

Simulated runs:
- GT backbone through every GT sample, with the backbone radius of the robot file (`cross_section.outer_radius`, 1 mm for robot C1).
- Disk $k$ ($k = 1, \dots, n$) at the GT sample nearest to $s_k = kL/n$ (sample $24k$ for robot C1, within $5.6 \cdot 10^{-17}$ m of $kL/n$) with the GT rotation $R_k$.
- Hole $m$ of disk $k$ at $p_k + R_k r_{m,k}$, with $r_{m,k}$ from the routing law of the robot file (`crest.robot.hole_positions`); the base holes at $r_{m,0}$ (the GT starts at the identity).
- Tendons as straight segments between consecutive holes, from the base to the tip disk, the tendon geometry of the ground-truth solver.
- Estimate through the estimate samples, which are the GT arclengths; errors at every sample: position $\|\hat p - p\|$ in mm, or orientation $\arccos((\mathrm{tr}(\hat R^\top R) - 1)/2)$ in degrees (the formula of the figures).

Experimental runs:
- GT as the disk centers (spheres) and the display spline of the figures (not-a-knot cubic spline in the disk index, 100 samples; plotting.md).
- Disks 1 to 10 oriented along the spline tangent, with rotation-minimizing frames from the base (display only); disk 0 sits at the root and is drawn as the base plate (Dash et al.).
- No tendons: the routing of the experimental groups is not part of the data.
- Errors exist only at the disks (the dense estimate samples at the disk arclengths); continuous coloring interpolates them linearly in $s$, section coloring uses the mean of the two disk errors bounding a section, and the image carries a note saying so.
- Active-measurement markers at the measured disks; tip-direction stems (length 0.04 m, as F7) for the measured direction (black) and the estimated direction (method color), when the run has a measured direction.

Simulated single-run renders also mark the measured positions (the position of each pose measurement for S1 and S2).

Tubes are swept circles along each polyline with rotation-minimizing frames (double reflection method, Wang et al., ACM TOG 27(1), 2008), smooth shading, and capped ends; colors are a per-vertex (continuous) or per-face-corner (section) color attribute.

## Dimensions and visual-only parameters

| Parameter | Simulated | Experimental |
|---|---|---|
| Backbone radius | robot file (C1: 1 mm) | 0.5 mm (`hardware.yaml`: 1.0 mm Nitinol wire) |
| Disk outer radius | 12.5 mm (robot files; 1.25 times the 10 mm routing radius) | 10 mm (`hardware.yaml`) |
| Disk thickness | 2 mm (robot files) | 2 mm (renderer default; not in `hardware.yaml`) |
| Tendon radius | 0.225 mm (robot files; the 0.45 mm tendon of the experimental robot) | not drawn |
| Base plate | 50 mm square, 4 mm thick | same |
| Estimate radius | 1.75 (thick-estimate) or 1.0 (ghost-gt) times the backbone radius | same |
| Batch GT radius | 0.6 times the backbone radius | same |
| Marker radius, stem radius | 2.5 and 0.4 times the backbone radius | same |

`tdcr-modeling` gives the backbone radius and the tendon routing radius of C1 but no disk radius, disk thickness, or tendon diameter; the simulated values take the disk-to-routing-radius ratio (10 mm / 8 mm = 1.25) and the tendon diameter of the experimental robot, approved by the authors and stored in the `visual` block of the robot files of C1, C2, C3 (presets and datasets); `scene.json` records which values were used.

`hardware.yaml` (`crest/exp-hardware/v1`) records the dimensions of the experimental robot from [[Dash2026]](citing.md#dash2026), as provided by the authors: length 0.27 m in ten 27 mm segments; 1.0 mm Nitinol backbone; 11 spacer disks of 10 mm radius, the first at the root (drawn as the base plate); about 0.074 kg/m; one 0.45 mm nylon tendon, parallel-routed at 8 mm from the centerline. Tendons are not drawn for the experiments: the routing of the rotated-disk groups is not described, and the angle of the parallel tendon is not recorded.

## Camera, lights, reproducibility

- The camera frames every object with a margin of 8 % of the frame: orthographic projection for comparisons and batch overlays, perspective (70 mm lens) for single runs.
  The default view follows the figures (MATLAB `view(30, 30)` for simulated, `view(45, 25)` for experimental data), with an elevation of 18 deg for single runs, where a higher view lets the disks hide more of the backbone.
- Three disk-shaped area lights (key, fill, rim) are placed relative to the camera direction, at 2.5 times the scene extent; their power scales with the square of that distance.
- Cycles renders with seed 0 and OpenImageDenoise.
  The same `scene.json` renders to the same image on the same machine, device, and Blender version (test `test_render_is_reproducible`); images from different devices (Metal, CPU) differ slightly.
- GPU: Metal on macOS; OptiX, CUDA, HIP, oneAPI on Linux; otherwise the CPU, with a warning.

## Example

<!-- docs-test: run needs=blender setup=s3_results -->
```bash
crest render results/S3 --run-id 7 --preview --out results/S3/renders_preview
crest render results/S3 --mode batch --preview --out results/S3/renders_preview
```

## Tests

- `python/tests/test_blender.py` (no Blender): tube geometry; simulated disk centers equal the GT samples to 1e-12 m, holes equal $p + R r$ to 1e-12 m, tendon end points, per-vertex errors equal to the per-run metrics of `metrics.json`, section means, colors; experimental disks, spline, errors at the disks and their interpolation, markers, stems; batch scenes; camera framing; rejected requests; `crest render --scene-only`; compositing.
- `python/tests/test_blender_headless.py` (Blender 4.2 or `bpy` 4.2; skipped otherwise): the scene built in Blender, read back, equals `scene.json` (ring centroids, radii, color attributes, disk transforms, camera; 1e-6 m for float32 mesh coordinates); Blender's camera projection equals the Python one; the image is not blank; two renders are identical.
