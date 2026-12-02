import { useEffect } from 'react'
import { MapContainer, TileLayer, Marker, Polyline, Polygon, useMap, useMapEvents } from 'react-leaflet'
import L from 'leaflet'

// Numbered waypoint pin (last one badged as LAND).
function wpIcon(index, isLast) {
  const label = isLast ? 'L' : String(index + 1)
  const bg = isLast ? '#d9534f' : '#2d6cdf'
  return L.divIcon({
    className: 'wp-icon',
    html: `<div class="wp-pin" style="background:${bg}">${label}</div>`,
    iconSize: [26, 26],
    iconAnchor: [13, 13],
  })
}

function regionIcon(index) {
  return L.divIcon({
    className: 'wp-icon',
    html: `<div class="wp-pin" style="background:#e67e22;width:22px;height:22px;font-size:11px">${index + 1}</div>`,
    iconSize: [22, 22],
    iconAnchor: [11, 11],
  })
}

function droneIcon(hdg) {
  const rot = hdg == null ? 0 : hdg
  return L.divIcon({
    className: 'drone-icon',
    html: `<div class="drone-arrow" style="transform:rotate(${rot}deg)">▲</div>`,
    iconSize: [28, 28],
    iconAnchor: [14, 14],
  })
}

function personIcon() {
  return L.divIcon({
    className: 'wp-icon',
    html: `<div class="person-pin" title="Detected Person">P</div>`,
    iconSize: [28, 28],
    iconAnchor: [14, 14],
  })
}

function ClickToAdd({ onAdd }) {
  useMapEvents({ click(e) { onAdd(e.latlng.lat, e.latlng.lng) } })
  return null
}

// Pan to the drone the first time we get a fix.
function FollowDrone({ position }) {
  const map = useMap()
  useEffect(() => {
    if (position && !map.__panned) {
      map.setView([position.lat, position.lon], 18)
      map.__panned = true
    }
  }, [position, map])
  return null
}

export default function MapView({
  waypoints,
  regionPoints = [],
  planMode = 'waypoints',
  position,
  detectedPerson = null,
  onAddWaypoint,
  onMoveWaypoint,
  onDeleteWaypoint,
  onAddRegionPoint,
  onMoveRegionPoint,
  onDeleteRegionPoint,
}) {
  const center = position ? [position.lat, position.lon] : [17.4123, 78.1234]
  const line = waypoints.map((w) => [w.lat, w.lon])
  const poly = regionPoints.map((p) => [p.lat, p.lon])

  const handleMapClick = (lat, lon) => {
    if (planMode === 'region' && onAddRegionPoint) {
      onAddRegionPoint(lat, lon)
    } else if (onAddWaypoint) {
      onAddWaypoint(lat, lon)
    }
  }

  return (
    <MapContainer center={center} zoom={16} className="map">
      <TileLayer
        attribution='&copy; OpenStreetMap contributors'
        url="https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png"
      />
      <ClickToAdd onAdd={handleMapClick} />
      <FollowDrone position={position} />

      {poly.length >= 3 && (
        <Polygon
          positions={poly}
          pathOptions={{ color: '#e67e22', fillColor: '#e67e22', fillOpacity: 0.18, weight: 2, dashArray: '6 4' }}
        />
      )}
      {poly.length === 2 && (
        <Polyline positions={poly} color="#e67e22" weight={2} dashArray="6 4" />
      )}

      {regionPoints.map((p, i) => (
        <Marker
          key={`reg-${i}`}
          position={[p.lat, p.lon]}
          draggable
          icon={regionIcon(i)}
          eventHandlers={{
            dragend: (e) => {
              const ll = e.target.getLatLng()
              onMoveRegionPoint?.(i, ll.lat, ll.lng)
            },
            contextmenu: () => onDeleteRegionPoint?.(i),
          }}
        />
      ))}

      {line.length > 1 && <Polyline positions={line} color="#2d6cdf" weight={3} opacity={0.85} />}

      {waypoints.map((w, i) => (
        <Marker
          key={`wp-${i}`}
          position={[w.lat, w.lon]}
          draggable
          icon={wpIcon(i, i === waypoints.length - 1)}
          eventHandlers={{
            dragend: (e) => { const p = e.target.getLatLng(); onMoveWaypoint(i, p.lat, p.lng) },
            contextmenu: () => onDeleteWaypoint(i),
          }}
        />
      ))}

      {detectedPerson && (
        <Marker position={[detectedPerson[0], detectedPerson[1]]} icon={personIcon()} />
      )}

      {position && <Marker position={[position.lat, position.lon]} icon={droneIcon(position.hdg)} />}
    </MapContainer>
  )
}
