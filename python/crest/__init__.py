"""crest: continuum-robot state estimation (Python interface).

The Python package never re-implements estimation; it resolves configuration files,
calls the C++ applications, recomputes metrics, and drives MATLAB (ground truth).

Modules: `config` (run files, resolution, scenario-robot check), `io` (binary formats, tables,
measurement sets), `datasets` (registry), `synthesis`, `estimate` (method presets, requests),
`runner` (C++ applications, the `crest run` pipeline), `metrics` (Python recomputation), `lie`
(SO(3) utilities), `paper` (`crest paper reproduce`), `compare` (summary tables), `robot` and `gt`
(robot files, MATLAB ground truth), `doctor`,
`wizard`, `cli`, `api` (one function per command), and `plotting` (figures), and `blender` (renders).
"""

__version__ = "0.1.0"


def run(run_file, methods=None, bin_dir=None, snap_to_disks=False, echo=print):
    """`crest run` from Python: measurements, every method, evaluation, tables, figures (see `crest.api`)."""
    from crest import api
    return api.run(run_file, methods, bin_dir, snap_to_disks, echo)
