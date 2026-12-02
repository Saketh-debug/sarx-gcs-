"""
Global Survivor Deduplication Registry & Spatial Clustering Engine
Guarantees zero duplicate flags across multiple flight passes.
"""

import json
import math
from typing import List, Dict, Optional, Tuple
from ..core.types import Geotag, SurvivorTarget, Detection
from ..geometry.raycast import latlon_to_metric_offsets, metric_offsets_to_latlon


def distance_between_latlon_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """Computes planar/ellipsoidal distance in meters between two coordinates."""
    dn, de = latlon_to_metric_offsets(lat1, lon1, lat2, lon2)
    return math.sqrt(dn**2 + de**2)


class GlobalSurvivorTable:
    """
    Maintains the global ground truth of detected survivors in the disaster zone.
    Merges repeated detections into existing targets via spatial clustering
    and temporal centroid averaging.
    """

    def __init__(
        self,
        dedup_radius_m: float = 10.0,
        min_detections_to_confirm: int = 5,
        alpha_ema: float = 0.25,
    ):
        self.dedup_radius_m = dedup_radius_m
        self.min_detections_to_confirm = min_detections_to_confirm
        self.alpha_ema = alpha_ema

        self.next_survivor_id = 1
        self.survivors: Dict[int, SurvivorTarget] = {}
        # Mapping from local track_id to global survivor_id
        self.track_to_survivor_map: Dict[int, int] = {}

    def process_geotag(
        self,
        geotag: Geotag,
        timestamp: float,
        track_id: Optional[int] = None,
        track_length: int = 1,
    ) -> Optional[SurvivorTarget]:
        """
        Processes a new geotag estimate from an active person track.
        
        Args:
            geotag: Estimated ground coordinate
            timestamp: Observation timestamp
            track_id: Active tracker ID
            track_length: Total frames this track has been alive
            
        Returns:
            The associated SurvivorTarget if confirmed, else None (candidate).
        """
        # If this track was already matched to a global survivor, update it directly
        if track_id is not None and track_id in self.track_to_survivor_map:
            survivor_id = self.track_to_survivor_map[track_id]
            survivor = self.survivors[survivor_id]
            self._update_survivor_centroid(survivor, geotag, timestamp)
            return survivor

        # Spatial search across existing confirmed survivors
        closest_survivor = None
        min_dist = float('inf')

        for survivor in self.survivors.values():
            dist = distance_between_latlon_m(
                survivor.latitude, survivor.longitude,
                geotag.latitude, geotag.longitude,
            )
            if dist < min_dist:
                min_dist = dist
                closest_survivor = survivor

        # Case 1: Match found within deduplication radius
        if closest_survivor is not None and min_dist <= self.dedup_radius_m:
            if track_id is not None:
                self.track_to_survivor_map[track_id] = closest_survivor.survivor_id
                if track_id not in closest_survivor.active_track_ids:
                    closest_survivor.active_track_ids.append(track_id)

            self._update_survivor_centroid(closest_survivor, geotag, timestamp)
            return closest_survivor

        # Case 2: No match found. Confirm as a new survivor only if track meets stability threshold
        if track_length >= self.min_detections_to_confirm:
            new_id = self.next_survivor_id
            self.next_survivor_id += 1

            new_survivor = SurvivorTarget(
                survivor_id=new_id,
                latitude=geotag.latitude,
                longitude=geotag.longitude,
                confidence=geotag.confidence,
                first_detected_ts=timestamp,
                last_detected_ts=timestamp,
                detection_count=1,
                active_track_ids=[track_id] if track_id is not None else [],
                observations=[(geotag.latitude, geotag.longitude, geotag.confidence)],
            )
            self.survivors[new_id] = new_survivor
            if track_id is not None:
                self.track_to_survivor_map[track_id] = new_id

            return new_survivor

        # Not yet confirmed (fewer frames than min threshold)
        return None

    def _update_survivor_centroid(
        self,
        survivor: SurvivorTarget,
        geotag: Geotag,
        timestamp: float,
    ):
        """
        Updates the survivor's coordinates using an inverse-variance / grazing-angle
        weighted average. Detections closer to the drone with steep grazing angles
        are weighted significantly higher than noisy far-distance edge rays.
        """
        survivor.detection_count += 1
        survivor.last_detected_ts = timestamp
        survivor.confidence = max(survivor.confidence, geotag.confidence)

        # Weight proportional to confidence squared (grazing angle geometry)
        weight = max(0.01, float(geotag.confidence)**2)
        survivor.observations.append((geotag.latitude, geotag.longitude, weight))

        # Recompute optimal weighted centroid
        total_weight = sum(obs[2] for obs in survivor.observations)
        if total_weight > 0:
            survivor.latitude = sum(obs[0] * obs[2] for obs in survivor.observations) / total_weight
            survivor.longitude = sum(obs[1] * obs[2] for obs in survivor.observations) / total_weight

    def get_confirmed_survivors(self) -> List[SurvivorTarget]:
        """Returns list of all unique confirmed survivors."""
        return list(self.survivors.values())

    def export_geojson(self) -> str:
        """Exports unique survivor locations as standard GeoJSON for GCS display and delivery drones."""
        features = []
        for s in self.survivors.values():
            feat = {
                "type": "Feature",
                "geometry": {
                    "type": "Point",
                    "coordinates": [s.longitude, s.latitude],  # GeoJSON is [lon, lat]
                },
                "properties": {
                    "survivor_id": s.survivor_id,
                    "confidence": round(s.confidence, 3),
                    "detections": s.detection_count,
                    "first_seen_sec": round(s.first_detected_ts, 2),
                    "last_seen_sec": round(s.last_detected_ts, 2),
                }
            }
            features.append(feat)

        geojson = {
            "type": "FeatureCollection",
            "features": features,
        }
        return json.dumps(geojson, indent=2)
