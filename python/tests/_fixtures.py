"""Synthetic files of every binary format, written by the Python writers."""

import math

import numpy as np

from crest.io import binary

SPECIAL = [0.0, -0.0, 0.1, 1.0 / 3.0, 5e-324, -5e-324, 2.2250738585072014e-308, 1.7976931348623157e308,
           -2.5e-17, math.nextafter(1.0, 2.0), 0.39999999999999997]


def random_doubles(rng: np.random.Generator, n: int) -> np.ndarray:
    """n finite doubles: the special values mixed with doubles from random bit patterns."""
    out = []
    while len(out) < n:
        v = rng.integers(0, 2**64, size=n, dtype=np.uint64).view(np.float64)
        out.extend(v[np.isfinite(v)].tolist())
    pool = np.array(SPECIAL + out[:n])
    return pool[rng.permutation(len(pool))[:n]]


def records(rng, n: int) -> binary.Records:
    vals = random_doubles(rng, n * 19)
    data = np.zeros(n, dtype=binary.RECORD_DTYPE)
    data["s"] = vals[:n]
    data["p"] = vals[n:4 * n].reshape(n, 3)
    data["R"] = vals[4 * n:13 * n].reshape(n, 9)
    data["strain"] = vals[13 * n:19 * n].reshape(n, 6)
    return binary.Records(data)


def all_formats(seed: int = 7) -> dict:
    """Map format name -> object for the writer, one per format of docs/data_formats.md."""
    rng = np.random.default_rng(seed)
    gt = [binary.GtRun(rid, records(rng, n)) for rid, n in [(1, 5), (2, 1), (-3, 7)]]
    exp_c = [binary.ExperimentalRun(rid, random_doubles(rng, 4), random_doubles(rng, 12).reshape(4, 3))
             for rid in (1, 2)]
    exp_d = [binary.ExperimentalRun(1, random_doubles(rng, 3), random_doubles(rng, 9).reshape(3, 3), True,
                                    np.array([0.6, 0.0, 0.8])),
             binary.ExperimentalRun(2, random_doubles(rng, 3), random_doubles(rng, 9).reshape(3, 3), False,
                                    np.zeros(3))]
    est = [binary.EstimateRun(1, [2, 5, 7, 10], records(rng, 6)), binary.EstimateRun(9, [], records(rng, 2))]
    vals = random_doubles(rng, 28)
    vals[3] = float("nan")
    perf = binary.PerformanceFile(120, [binary.PerformanceEntry(11, 3, vals[:14]),
                                        binary.PerformanceEntry(21, 0, vals[14:])])
    perf_exp = binary.PerformanceFile(120, [binary.PerformanceEntry(11, 5, vals[:14])],
                                      np.array([[0.68, 12.0, 10.1], [0.71, 8.0, float("nan")]]))
    perf_116 = binary.PerformanceFile(116, [binary.PerformanceEntry(11, None, vals[:14])])
    return {
        "gt_batch": gt,
        "gt_single": records(rng, 4),
        "exp_positions": exp_c,
        "exp_posdir": exp_d,
        "estimate": est,
        "performance": perf,
        "performance_exp": perf_exp,
        "performance_116": perf_116,
    }


def fmt_of(key: str) -> str:
    return "performance" if key.startswith("performance") else key
