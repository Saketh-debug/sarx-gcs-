const METERS_PER_DEG_LAT = 111320.0

function toLocalXY(lat, lon, lat0, lon0) {
  const cosLat = Math.cos((lat0 * Math.PI) / 180)
  return {
    x: (lon - lon0) * METERS_PER_DEG_LAT * cosLat,
    y: (lat - lat0) * METERS_PER_DEG_LAT,
  }
}

function toLatLon(x, y, lat0, lon0) {
  const cosLat = Math.cos((lat0 * Math.PI) / 180)
  return {
    lat: Number((lat0 + y / METERS_PER_DEG_LAT).toFixed(7)),
    lon: Number((lon0 + x / (METERS_PER_DEG_LAT * cosLat)).toFixed(7)),
  }
}

function rotatePoint(p, rad) {
  const c = Math.cos(rad)
  const s = Math.sin(rad)
  return {
    x: p.x * c - p.y * s,
    y: p.x * s + p.y * c,
  }
}

export function polygonAreaSqM(polygon) {
  if (!polygon || polygon.length < 3) return 0
  const lat0 = polygon.reduce((s, p) => s + p.lat, 0) / polygon.length
  const lon0 = polygon.reduce((s, p) => s + p.lon, 0) / polygon.length
  const pts = polygon.map((p) => toLocalXY(p.lat, p.lon, lat0, lon0))
  let area = 0
  for (let i = 0; i < pts.length; i++) {
    const j = (i + 1) % pts.length
    area += pts[i].x * pts[j].y - pts[j].x * pts[i].y
  }
  return Math.abs(area) / 2
}

/**
 * Generate a boustrophedon (lawnmower) sweep path covering an enclosed polygon.
 */
export function generateSweepWaypoints(
  polygon,
  {
    spacingM = 15,
    angleDeg = 0,
    autoAngle = true,
    altM = 15,
    returnToLaunch = true,
    dronePos = null,
  } = {}
) {
  if (!polygon || polygon.length < 3) {
    return { waypoints: [], error: 'Draw at least 3 points to form an enclosed region.' }
  }
  const spacing = Math.max(2, Number(spacingM) || 15)
  const alt = Math.max(1, Math.min(120, Number(altM) || 15))

  const lat0 = polygon.reduce((s, p) => s + p.lat, 0) / polygon.length
  const lon0 = polygon.reduce((s, p) => s + p.lon, 0) / polygon.length
  const localPts = polygon.map((p) => toLocalXY(p.lat, p.lon, lat0, lon0))

  // Determine sweep angle (align with longest edge when autoAngle is enabled)
  let thetaRad = (Number(angleDeg) * Math.PI) / 180
  if (autoAngle) {
    let bestLenSq = -1
    for (let i = 0; i < localPts.length; i++) {
      const a = localPts[i]
      const b = localPts[(i + 1) % localPts.length]
      const dx = b.x - a.x
      const dy = b.y - a.y
      const lenSq = dx * dx + dy * dy
      if (lenSq > bestLenSq) {
        bestLenSq = lenSq
        thetaRad = Math.atan2(dy, dx)
      }
    }
  }

  // Rotate polygon so sweep lines are horizontal (y = const)
  const rotPts = localPts.map((p) => rotatePoint(p, -thetaRad))
  let yMin = Infinity
  let yMax = -Infinity
  for (const p of rotPts) {
    if (p.y < yMin) yMin = p.y
    if (p.y > yMax) yMax = p.y
  }

  const height = yMax - yMin
  if (height < 0.5) {
    return { waypoints: [], error: 'Enclosed region is too thin to sweep.' }
  }

  // Build scanline Y coordinates covering the full region
  const scanYs = []
  if (height <= spacing) {
    scanYs.push((yMin + yMax) / 2)
  } else {
    for (let y = yMin + spacing * 0.5; y <= yMax - spacing * 0.15; y += spacing) {
      scanYs.push(y)
    }
    if (scanYs.length === 0) {
      scanYs.push((yMin + yMax) / 2)
    } else if (yMax - scanYs[scanYs.length - 1] > spacing * 0.6) {
      scanYs.push(yMax - spacing * 0.25)
    }
  }

  const sweepRot = []
  let leftToRight = true

  for (const y of scanYs) {
    const xs = []
    for (let i = 0; i < rotPts.length; i++) {
      const a = rotPts[i]
      const b = rotPts[(i + 1) % rotPts.length]
      // Half-open interval avoids double-counting shared vertices
      if ((a.y <= y && b.y > y) || (b.y <= y && a.y > y)) {
        const t = (y - a.y) / (b.y - a.y)
        xs.push(a.x + t * (b.x - a.x))
      }
    }
    xs.sort((a, b) => a - b)

    const pairs = []
    for (let i = 0; i + 1 < xs.length; i += 2) {
      if (xs[i + 1] - xs[i] >= 0.5) {
        pairs.push([xs[i], xs[i + 1]])
      }
    }
    if (pairs.length === 0) continue

    if (!leftToRight) pairs.reverse()
    for (const [x0, x1] of pairs) {
      if (leftToRight) {
        sweepRot.push({ x: x0, y })
        sweepRot.push({ x: x1, y })
      } else {
        sweepRot.push({ x: x1, y })
        sweepRot.push({ x: x0, y })
      }
    }
    leftToRight = !leftToRight
  }

  if (sweepRot.length === 0) {
    return { waypoints: [], error: 'Could not generate sweep lines inside polygon.' }
  }

  // Rotate back to ENU and convert to lat/lon
  const waypoints = sweepRot.map((rp) => {
    const enu = rotatePoint(rp, thetaRad)
    const ll = toLatLon(enu.x, enu.y, lat0, lon0)
    return { ...ll, alt }
  })

  // Optional final landing waypoint at drone launch position (or first polygon vertex)
  if (returnToLaunch) {
    if (dronePos && dronePos.lat && dronePos.lon) {
      waypoints.push({
        lat: Number(dronePos.lat.toFixed(7)),
        lon: Number(dronePos.lon.toFixed(7)),
        alt,
      })
    } else {
      waypoints.push({
        lat: Number(polygon[0].lat.toFixed(7)),
        lon: Number(polygon[0].lon.toFixed(7)),
        alt,
      })
    }
  }

  if (waypoints.length > 255) {
    return {
      waypoints: [],
      error: `Generated ${waypoints.length} waypoints (max 255). Increase sweep spacing.`,
    }
  }

  return { waypoints, error: null }
}
