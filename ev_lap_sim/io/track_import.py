"""Real track-trace import — Phase 4.

Reconstruction flow (same technique as the MATLAB project `fsgmatlab_v2`):

1. Reads lat-long points from GPX, KML or CSV (or x-y in meters from CSV).
2. Projects to a local plane in meters (equirectangular approximation —
   negligible error at circuit scale).
3. Resamples the trace at uniform arc-length spacing.
4. Smooths x(s) and y(s) with Savitzky-Golay (removes GPS noise).
5. Heading psi(s) = atan2(dy, dx), unwrapped.
6. Curvature kappa(s) = d(psi)/ds via the Savitzky-Golay filter's own
   derivative (deriv=1).

A closed circuit is detected automatically (start ≈ end) and, in that case,
the filters use a periodic boundary (mode="wrap") so the finish-line region
is not distorted.
"""

from __future__ import annotations

import re
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pandas as pd
from scipy.signal import savgol_filter

from ..models.track import Track

R_EARTH = 6371000.0  # mean Earth radius [m]


# ----------------------------------------------------------------------
# Point reading
# ----------------------------------------------------------------------
def _read_gpx(path: Path) -> tuple[np.ndarray, np.ndarray]:
    """Returns (lat, lon) in degrees from a GPX file."""
    tree = ET.parse(path)
    lats, lons = [], []
    for el in tree.iter():
        tag = el.tag.rsplit("}", 1)[-1]  # ignore namespace
        if tag in ("trkpt", "rtept", "wpt"):
            lats.append(float(el.attrib["lat"]))
            lons.append(float(el.attrib["lon"]))
    if len(lats) < 4:
        raise ValueError(f"GPX has too few track points: {path}")
    return np.asarray(lats), np.asarray(lons)


def _read_kml(path: Path) -> tuple[np.ndarray, np.ndarray]:
    """Returns (lat, lon) in degrees from a KML file (<coordinates> tag)."""
    text = Path(path).read_text(encoding="utf-8")
    blocks = re.findall(r"<coordinates>(.*?)</coordinates>", text, re.DOTALL)
    if not blocks:
        raise ValueError(f"KML has no <coordinates> tag: {path}")
    # use the block with the most points (the main trace)
    best = max(blocks, key=lambda b: len(b.split()))
    lats, lons = [], []
    for token in best.split():
        parts = token.split(",")
        if len(parts) >= 2:
            lons.append(float(parts[0]))
            lats.append(float(parts[1]))
    if len(lats) < 4:
        raise ValueError(f"KML has too few points: {path}")
    return np.asarray(lats), np.asarray(lons)


def _read_csv(path: Path) -> tuple[np.ndarray, np.ndarray, bool]:
    """Reads a CSV with lat/lon columns (degrees) OR x/y (meters).

    Returns (a, b, is_latlon): (lat, lon, True) or (x, y, False).
    Accepted names (case-insensitive): lat/latitude, lon/lng/longitude, x, y.
    """
    df = pd.read_csv(path)
    cols = {c.lower().strip(): c for c in df.columns}
    lat_col = next((cols[k] for k in ("lat", "latitude") if k in cols), None)
    lon_col = next((cols[k] for k in ("lon", "lng", "long", "longitude") if k in cols), None)
    if lat_col and lon_col:
        return df[lat_col].to_numpy(float), df[lon_col].to_numpy(float), True
    if "x" in cols and "y" in cols:
        return df[cols["x"]].to_numpy(float), df[cols["y"]].to_numpy(float), False
    raise ValueError(
        f"CSV needs lat/lon or x/y columns — found: {list(df.columns)}"
    )


def latlon_to_xy(lat: np.ndarray, lon: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Local equirectangular projection: degrees -> meters in the track plane."""
    lat0 = np.deg2rad(np.mean(lat))
    lon0 = np.deg2rad(np.mean(lon))
    x = R_EARTH * np.cos(lat0) * (np.deg2rad(lon) - lon0)
    y = R_EARTH * (np.deg2rad(lat) - lat0)
    return x, y


# ----------------------------------------------------------------------
# Curvature reconstruction
# ----------------------------------------------------------------------
def track_from_xy(
    x: np.ndarray,
    y: np.ndarray,
    name: str = "imported_track",
    ds: float = 1.0,
    smooth_window_m: float = 15.0,
    closed: bool | None = None,
    closed_tol_m: float = 15.0,
    width: float | None = None,
) -> Track:
    """Builds a Track from x-y points in meters.

    smooth_window_m: Savitzky-Golay window width in METERS (converted to
    an odd number of samples). Increase it if the GPS is noisy.
    """
    x = np.asarray(x, float)
    y = np.asarray(y, float)
    if len(x) < 4:
        raise ValueError("track needs at least 4 points")

    # remove consecutive duplicate points
    d = np.hypot(np.diff(x), np.diff(y))
    keep = np.concatenate([[True], d > 1e-6])
    x, y = x[keep], y[keep]

    # closed-circuit detection
    gap = float(np.hypot(x[-1] - x[0], y[-1] - y[0]))
    if closed is None:
        closed = gap < closed_tol_m
    if closed and gap > 1e-6:
        # close the trace by repeating the first point
        x = np.concatenate([x, x[:1]])
        y = np.concatenate([y, y[:1]])

    # uniform resampling by traveled distance
    dist = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(x), np.diff(y)))])
    length = float(dist[-1])
    s = np.arange(0.0, length, ds)
    xr = np.interp(s, dist, x)
    yr = np.interp(s, dist, y)

    mode = "wrap" if closed else "interp"
    window = max(int(round(smooth_window_m / ds)) // 2 * 2 + 1, 5)  # odd >= 5
    window = min(window, len(s) - 1 if (len(s) - 1) % 2 == 1 else len(s) - 2)
    xs = savgol_filter(xr, window, polyorder=3, mode=mode)
    ys = savgol_filter(yr, window, polyorder=3, mode=mode)

    # heading and curvature = d(psi)/ds
    dx = np.gradient(xs, ds)
    dy = np.gradient(ys, ds)
    psi = np.arctan2(dy, dx)
    if closed:
        # wrapped angular difference (robust to the +-pi jump and the lap seam)
        dpsi = np.diff(psi, append=psi[:1])
        dpsi = (dpsi + np.pi) % (2.0 * np.pi) - np.pi
        kappa_raw = dpsi / ds
        kappa = savgol_filter(kappa_raw, window, polyorder=3, mode="wrap")
    else:
        kappa_raw = np.gradient(np.unwrap(psi), ds)
        kappa = savgol_filter(kappa_raw, window, polyorder=3, mode="interp")

    return Track(name=name, s=s, curvature=kappa, closed=bool(closed), width=width)


def import_track(
    path: str | Path,
    name: str | None = None,
    ds: float = 1.0,
    smooth_window_m: float = 15.0,
    closed: bool | None = None,
    width: float | None = None,
) -> Track:
    """Imports a track from GPX, KML or CSV (lat-long or x-y)."""
    path = Path(path)
    ext = path.suffix.lower()
    if ext == ".gpx":
        lat, lon = _read_gpx(path)
        x, y = latlon_to_xy(lat, lon)
    elif ext == ".kml":
        lat, lon = _read_kml(path)
        x, y = latlon_to_xy(lat, lon)
    elif ext == ".csv":
        a, b, is_latlon = _read_csv(path)
        x, y = latlon_to_xy(a, b) if is_latlon else (a, b)
    else:
        raise ValueError(f"unsupported format: {ext} (use .gpx, .kml or .csv)")
    return track_from_xy(
        x, y,
        name=name or path.stem,
        ds=ds,
        smooth_window_m=smooth_window_m,
        closed=closed,
        width=width,
    )
