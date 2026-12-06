"""Binary mask -> coarse boundary polygon, in pure NumPy (no OpenCV / scikit-image).

Pixel coordinates follow the Rust side's `PixelCentre::Integer` convention: pixel
`(x, y)` has its centre at `(x, y)`. The traced boundary runs through the centres of the
outermost mask pixels, so it sits about half a pixel inside the mask edge. That is well
inside what the classical subpixel refinement corrects.
"""

from __future__ import annotations

from collections import deque

import numpy as np

# Moore neighbourhood, clockwise in image coordinates (x right, y down), starting west.
_MOORE = [(-1, 0), (-1, -1), (0, -1), (1, -1), (1, 0), (1, 1), (0, 1), (-1, 1)]


def component_containing(mask: np.ndarray, seed_xy: tuple[int, int]) -> np.ndarray:
    """8-connected component of `mask` that contains pixel `seed_xy` (empty if it is background)."""
    h, w = mask.shape
    out = np.zeros_like(mask, dtype=bool)
    sx, sy = seed_xy
    if not (0 <= sx < w and 0 <= sy < h) or not mask[sy, sx]:
        return out
    out[sy, sx] = True
    queue = deque([(sx, sy)])
    while queue:
        x, y = queue.popleft()
        for dx, dy in _MOORE:
            nx, ny = x + dx, y + dy
            if 0 <= nx < w and 0 <= ny < h and mask[ny, nx] and not out[ny, nx]:
                out[ny, nx] = True
                queue.append((nx, ny))
    return out


def connected_components(mask: np.ndarray) -> list[np.ndarray]:
    """All 8-connected components of `mask`, largest first."""
    remaining = mask.astype(bool).copy()
    comps: list[np.ndarray] = []
    while True:
        ys, xs = np.nonzero(remaining)
        if len(xs) == 0:
            break
        comp = component_containing(remaining, (int(xs[0]), int(ys[0])))
        remaining &= ~comp
        comps.append(comp)
    comps.sort(key=lambda c: int(c.sum()), reverse=True)
    return comps


def largest_component(mask: np.ndarray) -> np.ndarray:
    """Largest 8-connected component of `mask` (all-False if the mask is empty)."""
    comps = connected_components(mask)
    return comps[0] if comps else np.zeros_like(mask, dtype=bool)


def trace_outer_boundary(component: np.ndarray) -> list[tuple[int, int]]:
    """Moore-neighbour trace of the outer boundary of one connected component.

    Returns boundary pixels `(x, y)` in clockwise image order. Holes are ignored.
    """
    h, w = component.shape
    padded = np.zeros((h + 2, w + 2), dtype=bool)
    padded[1:-1, 1:-1] = component
    ys, xs = np.nonzero(padded)
    if len(xs) == 0:
        return []
    # Start: top-most, then left-most pixel; we arrive at it from the west (background).
    y0 = int(ys.min())
    x0 = int(xs[ys == y0].min())
    start = (x0, y0)
    boundary = [start]
    cur = start
    back = 0  # index into _MOORE of the neighbour we came from (west)
    max_steps = 8 * int(padded.sum()) + 16
    for _ in range(max_steps):
        found = False
        for k in range(1, 9):
            idx = (back + k) % 8
            nx, ny = cur[0] + _MOORE[idx][0], cur[1] + _MOORE[idx][1]
            if padded[ny, nx]:
                # The neighbour examined just before this one is background; from the new
                # pixel it lies in the direction (prev - new).
                pidx = (back + k - 1) % 8
                px, py = cur[0] + _MOORE[pidx][0], cur[1] + _MOORE[pidx][1]
                back = _MOORE.index((px - nx, py - ny))
                cur = (nx, ny)
                found = True
                break
        if not found:  # isolated pixel
            break
        if cur == start:
            break
        boundary.append(cur)
    return [(x - 1, y - 1) for x, y in boundary]


def simplify_closed_rdp(points: list[tuple[float, float]], eps: float) -> list[tuple[float, float]]:
    """Ramer-Douglas-Peucker simplification of a closed polyline."""
    n = len(points)
    if n <= 4:
        return list(points)
    pts = np.asarray(points, dtype=np.float64)
    # Split the loop at the point farthest from the first one, simplify both halves.
    far = int(np.argmax(np.hypot(*(pts - pts[0]).T)))
    keep = np.zeros(n + 1, dtype=bool)
    ring = np.vstack([pts, pts[:1]])
    keep[[0, far, n]] = True
    stack = [(0, far), (far, n)]
    while stack:
        a, b = stack.pop()
        if b - a < 2:
            continue
        seg = ring[b] - ring[a]
        rel = ring[a + 1 : b] - ring[a]
        norm = float(np.hypot(*seg))
        if norm < 1e-12:
            dist = np.hypot(rel[:, 0], rel[:, 1])
        else:
            dist = np.abs(seg[0] * rel[:, 1] - seg[1] * rel[:, 0]) / norm
        k = int(np.argmax(dist))
        if dist[k] > eps:
            mid = a + 1 + k
            keep[mid] = True
            stack.append((a, mid))
            stack.append((mid, b))
    return [(float(x), float(y)) for x, y in ring[:n][keep[:n]]]


def mask_to_polygon(
    mask: np.ndarray,
    *,
    seed_xy: tuple[int, int] | None = None,
    rdp_eps_px: float = 0.75,
    min_area_px: int = 150,
) -> list[list[float]] | None:
    """Coarse closed polygon `[[u, v], ...]` of one component of `mask`.

    The component containing `seed_xy` is used when given and inside the mask, otherwise
    the largest one. Returns `None` when there is no component of at least `min_area_px`.
    """
    mask = np.asarray(mask).astype(bool)
    comp = None
    if seed_xy is not None:
        comp = component_containing(mask, seed_xy)
        if not comp.any():
            comp = None
    if comp is None:
        comp = largest_component(mask)
    if int(comp.sum()) < min_area_px:
        return None
    boundary = trace_outer_boundary(comp)
    if len(boundary) < 8:
        return None
    simplified = simplify_closed_rdp([(float(x), float(y)) for x, y in boundary], rdp_eps_px)
    if len(simplified) < 3:
        return None
    return [[round(x, 2), round(y, 2)] for x, y in simplified]


def polygon_area(points: list[list[float]]) -> float:
    """Unsigned shoelace area of a closed polygon."""
    pts = np.asarray(points, dtype=np.float64)
    x, y = pts[:, 0], pts[:, 1]
    return 0.5 * abs(float(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1))))


def otsu_threshold(gray: np.ndarray) -> int:
    """Otsu threshold of a uint8 image (pixels strictly above it are foreground)."""
    hist = np.bincount(np.asarray(gray, dtype=np.uint8).ravel(), minlength=256).astype(np.float64)
    total = hist.sum()
    cum = np.cumsum(hist)
    cum_mean = np.cumsum(hist * np.arange(256))
    w0 = cum
    w1 = total - cum
    with np.errstate(divide="ignore", invalid="ignore"):
        m0 = cum_mean / w0
        m1 = (cum_mean[-1] - cum_mean) / w1
        between = w0 * w1 * (m0 - m1) ** 2
    between[~np.isfinite(between)] = -1.0
    return int(np.argmax(between))
