"""Experimental: camera floor check for things the LIDAR cannot see.

The LIDAR sees one thin slice about 10 cm off the floor. It misses low
things: a rope toy, chair-base legs, a cable. A forward-looking camera can
catch them by colour: learn what the floors look like, then treat anything
in the robot's path that does not look like floor as an obstacle at the
distance its image row implies.

Needs numpy and Pillow (`pip install xv21[vision]`). Calibrate for your own
camera mount: see `Calibration`. The camera is blind close to the bumper
(about 22 cm on our mount), so obstacles must be caught on the way in.
"""
import io
import os
from dataclasses import dataclass

import numpy as np
from PIL import Image, ImageDraw

H_BINS, S_BINS, V_BINS = 18, 8, 8
W, H = 320, 180                 # the check runs at this size


@dataclass
class Calibration:
    """Image row of the floor at distance D (m, from the LIDAR centre):
    row = row0 + rowk / D, in pixels of a W x H frame. Fit it by placing the
    robot at several measured distances from a wall and reading the row of
    the wall/floor line. Defaults: a 1280x720 webcam ~17 cm up, scaled to 320x180."""
    row0: float = 56.0
    rowk: float = 50.0
    focal: float = 292.5        # px at W x H
    cx: float = 160.0
    front_edge: float = 0.200   # m, LIDAR centre to bumper
    half_corridor: float = 0.215    # m, half body width + margin
    d_far: float = 1.2          # m, look no further (the LIDAR covers the rest)
    row_bottom: int = 163       # rows below this show the robot itself

    def row_to_d(self, row):
        return self.rowk / (row - self.row0) if row > self.row0 else 99.0

    @property
    def row_top(self):
        return int(self.row0 + self.rowk / self.d_far)

    def corridor_cols(self, row):
        half_px = self.focal * self.half_corridor / self.row_to_d(row)
        return max(0, int(self.cx - half_px)), min(W, int(self.cx + half_px))


def hsv_bins(rgb):
    hsv = np.asarray(Image.fromarray(rgb).convert("HSV")).astype(np.int32)
    h = hsv[..., 0] * H_BINS // 256
    s = hsv[..., 1] * S_BINS // 256
    v = hsv[..., 2] * V_BINS // 256
    return (h * S_BINS + s) * V_BINS + v


def load_frame(src):
    """path, bytes or PIL image -> W x H RGB array."""
    if isinstance(src, Image.Image):
        im = src
    else:
        im = Image.open(io.BytesIO(src) if isinstance(src, bytes) else src)
        im.draft("RGB", (W, H))
    im = im.convert("RGB")
    if im.size != (W, H):
        im = im.resize((W, H))
    return np.asarray(im)


class FloorCheck:
    """Floor-colour palette plus the obstacle test."""

    block_h, block_w = 4, 8
    block_frac = 0.5      # a block is non-floor when this share of its pixels is
    min_blocks = 2        # side-by-side non-floor blocks needed
    min_share = 0.0015    # share of samples a colour bin needs to count as floor

    def __init__(self, palette=None, cal=None):
        self.cal = cal or Calibration()
        self.palette = palette
        if palette and os.path.exists(palette):
            self.counts = np.load(palette)
        else:
            self.counts = np.zeros(H_BINS * S_BINS * V_BINS, np.int64)
        self._update()

    def _update(self):
        # Only COMMON colours are floor: a rug's dark flecks and shadows must
        # not teach it that black is floor (that version drove at black casters).
        total = max(1, int(self.counts.sum()))
        ok = (self.counts >= self.min_share * total).reshape(H_BINS, S_BINS, V_BINS)
        # tolerance: hue +-1 (wraps), saturation +-1, and BRIGHTER only
        # (glare brightens a floor; nothing turns a floor black)
        g = ok.copy()
        g |= np.roll(ok, 1, axis=0) | np.roll(ok, -1, axis=0)
        sh = np.zeros_like(ok); sh[:, 1:, :] = ok[:, :-1, :]; g |= sh
        sh = np.zeros_like(ok); sh[:, :-1, :] = ok[:, 1:, :]; g |= sh
        sh = np.zeros_like(ok); sh[:, :, 1:] = ok[:, :, :-1]; g |= sh
        self.ok = g.reshape(-1)

    def add_sample(self, rgb, box):
        """Teach floor colours from a box (x0, y0, x1, y1) of a W x H frame."""
        x0, y0, x1, y1 = box
        b = hsv_bins(rgb[y0:y1, x0:x1])
        self.counts += np.bincount(b.reshape(-1), minlength=self.counts.size)
        self._update()

    def save(self, path=None):
        np.save(path or self.palette, self.counts)

    def check(self, rgb):
        """-> (free_mm from the bumper, or None if nothing seen; non-floor blocks).
        An obstacle must be at least `min_blocks` wide AND two block rows tall,
        so flat floor marks (a rug binding, a stripe) do not stop the robot."""
        c, bh, bw = self.cal, self.block_h, self.block_w
        bad = ~self.ok[hsv_bins(rgb)]
        rows = list(range(c.row_bottom - bh, c.row_top - 1, -bh))     # nearest first
        grid = {}
        for r0 in rows:
            c0, c1 = c.corridor_cols(r0 + bh / 2)
            for col in range(c0 - c0 % bw, c1, bw):
                if bad[r0:r0 + bh, col:col + bw].mean() >= self.block_frac:
                    grid[(r0, col)] = True
        nearest = None
        for r0 in rows:
            run = []
            c0, c1 = c.corridor_cols(r0 + bh / 2)
            for col in list(range(c0 - c0 % bw, c1, bw)) + [None]:
                if col is not None and grid.get((r0, col)):
                    run.append(col)
                    continue
                if len(run) >= self.min_blocks and any(grid.get((r0 - bh, x + k * bw))
                                                       for x in run for k in (-1, 0, 1)):
                    nearest = r0 + bh      # bottom edge: where it meets the floor
                    break
                run = []
            if nearest is not None:
                break
        blocks = sorted(grid)
        if nearest is None:
            return None, blocks
        return int((c.row_to_d(nearest) - c.front_edge) * 1000), blocks

    def annotate(self, rgb, free, blocks, out):
        c = self.cal
        im = Image.fromarray(rgb).resize((W * 2, H * 2))
        d = ImageDraw.Draw(im)
        for r in range(c.row_top, c.row_bottom, 2):
            c0, c1 = c.corridor_cols(r)
            d.point([(c0 * 2, r * 2), (c1 * 2, r * 2)], fill=(0, 255, 0))
        for r0, col in blocks:
            d.rectangle([col * 2, r0 * 2, (col + self.block_w) * 2 - 1, (r0 + self.block_h) * 2 - 1],
                        outline=(255, 0, 0))
        d.text((6, 6), "clear" if free is None else "OBSTACLE %d mm from bumper" % free,
               fill=(255, 255, 0) if free is None else (255, 0, 0))
        im.save(out, quality=85)
