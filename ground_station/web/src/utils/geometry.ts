/**
 * Strict point-in-polygon check matching pi_scripts/kml_coverage.py.
 * Projects WGS84 coordinates to local East/North meters around the polygon centroid.
 */

function metersPerDeg(latDeg: number): [number, number] {
  const latRad = (latDeg * Math.PI) / 180;
  const mPerDegLat =
    111132.92 - 559.82 * Math.cos(2 * latRad) + 1.175 * Math.cos(4 * latRad);
  const mPerDegLon = Math.max(
    1.0,
    111412.84 * Math.cos(latRad) - 93.5 * Math.cos(3 * latRad)
  );
  return [mPerDegLat, mPerDegLon];
}

function pointOnSegment(
  px: number,
  py: number,
  ax: number,
  ay: number,
  bx: number,
  by: number,
  tol = 1e-6
): boolean {
  const cross = Math.abs((bx - ax) * (py - ay) - (by - ay) * (px - ax));
  const segLen = Math.hypot(bx - ax, by - ay);
  if (segLen <= 1e-12) return Math.hypot(px - ax, py - ay) <= tol;
  if (cross / segLen > tol) return false;
  const dot = (px - ax) * (bx - ax) + (py - ay) * (by - ay);
  return dot >= -tol * segLen && dot <= segLen * segLen + tol * segLen;
}

/**
 * Return true if (lat, lon) lies strictly inside or on the edge of the boundary polygon.
 * When fewer than 3 vertices are provided (no closed polygon), returns true.
 */
export function isPointInBoundaryLatLon(
  lat: number,
  lon: number,
  boundary: [number, number][],
  tolM = 1e-6
): boolean {
  if (!boundary || boundary.length < 3) return true;
  let lat0 = 0;
  let lon0 = 0;
  for (const [bLat, bLon] of boundary) {
    lat0 += bLat;
    lon0 += bLon;
  }
  lat0 /= boundary.length;
  lon0 /= boundary.length;
  const [mLat, mLon] = metersPerDeg(lat0);

  const px = (lon - lon0) * mLon;
  const py = (lat - lat0) * mLat;
  const poly = boundary.map(([bLat, bLon]) => [(bLon - lon0) * mLon, (bLat - lat0) * mLat] as const);

  let inside = false;
  for (let i = 0; i < poly.length; i++) {
    const [x1, y1] = poly[i];
    const [x2, y2] = poly[(i + 1) % poly.length];
    if (pointOnSegment(px, py, x1, y1, x2, y2, tolM)) return true;
    if ((y1 > py) !== (y2 > py)) {
      const xInt = x1 + ((py - y1) * (x2 - x1)) / (y2 - y1);
      if (px < xInt) inside = !inside;
    }
  }
  return inside;
}
