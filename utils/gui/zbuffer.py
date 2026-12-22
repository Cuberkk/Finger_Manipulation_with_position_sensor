"""Orthographic, flat-shaded software rasterization for the participant display."""
from __future__ import annotations

import numpy as np


def _expand(lengths):
    """Return the parent index and local offset for each element of a run."""
    starts = np.cumsum(lengths) - lengths
    parent = np.repeat(np.arange(len(lengths)), lengths)
    return parent, np.arange(len(parent)) - starts[parent]


def _first_pixel(coordinate, limit):
    # Include top/left edges and exclude bottom/right edges at pixel centres.
    return np.clip(np.ceil(coordinate - .5), 0, limit).astype(np.intp)


def _scanlines(triangles, width, height):
    """Intersect each covered row with the two edges crossing its centre."""
    order = np.argsort(triangles[:, :, 1], axis=1)
    top, middle, bottom = np.take_along_axis(triangles, order[:, :, None], axis=1).transpose(1, 0, 2)
    first = _first_pixel(top[:, 1], height)
    stop = _first_pixel(bottom[:, 1], height)
    face, offset = _expand(stop - first)
    y = first[face] + offset

    def edge(start, end, index):
        # Always interpolate from the upper endpoint, including on shared edges.
        delta = end - start
        slope = delta[:, (0, 2)] / np.where(delta[:, 1] == 0, 1., delta[:, 1])[:, None]
        dy = y + .5 - start[index, 1]
        return (start[index, 0] + dy * slope[index, 0],
                start[index, 2] + dy * slope[index, 1])

    # One edge spans the full height. The other changes at the middle vertex.
    xa, za = edge(top, bottom, face)
    short = face + (y + .5 >= middle[face, 1]) * len(top)
    xb, zb = edge(np.vstack((top, middle)), np.vstack((middle, bottom)), short)
    left = _first_pixel(np.minimum(xa, xb), width)
    right = _first_pixel(np.maximum(xa, xb), width)
    keep = left < right
    dz = (zb[keep] - za[keep]) / (xb[keep] - xa[keep])
    z = za[keep] + (left[keep] + .5 - xa[keep]) * dz
    return face[keep], y[keep] * width + left[keep], (right - left)[keep], z, dz


def rasterize(triangles, colors, width, height):
    """Return an RGB image from screen X/Y, camera Z and one RGB per face.

    Camera Z increases toward the viewer. Interpolating it along each scanline
    gives the depth at each pixel, even when overlapping faces cross in depth.
    """
    rgb = np.full((height * width, 3), 255, dtype=np.uint8)
    depth = np.full(height * width, -np.inf)
    face, start, count, z, dz = _scanlines(triangles, width, height)
    # Bound transient fragment arrays on large windows and overlapping parts.
    ends = np.cumsum(count)
    first = 0
    while first < len(count):
        stop = np.searchsorted(ends, ends[first] + 131072, side="right")
        row, dx = _expand(count[first:stop])
        row += first
        pixel = start[row] + dx
        sample = z[row] + dx * dz[row]
        # Repeated indices make a plain scatter insufficient. Seed each pixel
        # with one candidate, then reduce only those still closer to the eye.
        depth[pixel] = np.maximum(depth[pixel], sample)
        closer = sample > depth[pixel]
        np.maximum.at(depth, pixel[closer], sample[closer])
        visible = sample == depth[pixel]
        rgb[pixel[visible]] = colors[face[row[visible]]]
        first = stop
    return rgb.reshape(height, width, 3)
