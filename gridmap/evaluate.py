"""Accuracy metrics for simulator runs (where we know the true room)."""
import math
import numpy as np
from scipy.ndimage import distance_transform_edt


def map_accuracy(grid, truth_occ, tol=0.10):
    """Compare a built map to the true walls.
    precision: share of cells the map calls 'wall' that are within tol of a real wall
    coverage:  share of real wall cells (that were seen) within tol of a mapped wall
    free_ok:   share of cells the map calls 'free' that are not inside a real wall"""
    p = grid.probability()
    occ = p > grid.cfg.occ_threshold
    free = p < grid.cfg.free_threshold
    d_truth = distance_transform_edt(~truth_occ) * grid.res
    d_map = distance_transform_edt(~occ) * grid.res if occ.any() else np.full(occ.shape, np.inf)
    precision = float((d_truth[occ] <= tol).mean()) if occ.any() else 0.0
    # only count real walls near explored space (the robot can't map what it never saw)
    known = occ | free
    d_known = distance_transform_edt(~known) * grid.res
    seen_walls = truth_occ & (d_known <= 0.15)
    coverage = float((d_map[seen_walls] <= tol).mean()) if seen_walls.any() else 0.0
    free_ok = float((d_truth[free] > grid.res * 0.5).mean()) if free.any() else 0.0
    return {"wall_precision": round(precision, 3), "wall_coverage": round(coverage, 3),
            "free_correct": round(free_ok, 3), **grid.counts()}


def pose_error(est, truth):
    return (math.hypot(est[0] - truth[0], est[1] - truth[1]),
            abs((est[2] - truth[2] + math.pi) % (2 * math.pi) - math.pi))
