"""Autoware map XY <-> WGS84 lat/lon for a TransverseMercator map.

The CRS is built exactly the way cuip_v2x_emergency_yield's MapInfoProjection
builds it (same proj4 string, same number formatting, same validation), so
that inverse() here is the exact inverse of the yield node's forward(). No
runtime import of the yield package: the round trip is checked in the tests.

Only projector_type TransverseMercator with vertical_datum WGS84 is accepted.
Everything else raises ValueError and the generator refuses to publish.
"""
import math

from pyproj import CRS, Transformer

MAX_LOCAL_RADIUS_M = 50000.0  # same limit as the yield node's forward()


class TmercProjection:
    def __init__(self, projector_type, vertical_datum, lat0, lon0, scale_factor):
        lat0, lon0, scale = float(lat0), float(lon0), float(scale_factor)
        if projector_type != 'TransverseMercator':
            raise ValueError(f'unsupported projector_type {projector_type!r} '
                             '(only TransverseMercator)')
        if vertical_datum != 'WGS84':
            raise ValueError(f'unsupported vertical_datum {vertical_datum!r} (only WGS84)')
        if not (math.isfinite(lat0) and -85 < lat0 < 85
                and math.isfinite(lon0) and -180 <= lon0 <= 180
                and math.isfinite(scale) and scale > 0):
            raise ValueError(f'invalid projector origin/scale: lat={lat0} lon={lon0} k={scale}')
        self.projector_type = projector_type
        self.vertical_datum = vertical_datum
        self.lat0, self.lon0, self.scale = lat0, lon0, scale
        local = CRS.from_proj4(
            f'+proj=tmerc +lat_0={lat0:.15g} '
            f'+lon_0={lon0:.15g} '
            f'+k={scale:.12g} '
            '+x_0=0 +y_0=0 +datum=WGS84 +units=m +no_defs')
        self._fwd = Transformer.from_crs(CRS.from_epsg(4326), local, always_xy=True)
        self._inv = Transformer.from_crs(local, CRS.from_epsg(4326), always_xy=True)

    @classmethod
    def from_msg(cls, msg):
        """From autoware_map_msgs/MapProjectorInfo (scale_factor is float32;
        float() of it gives the same value the yield node uses)."""
        return cls(msg.projector_type, msg.vertical_datum, msg.map_origin.latitude,
                   msg.map_origin.longitude, msg.scale_factor)

    def describe(self):
        return (f'{self.projector_type}/{self.vertical_datum} origin=({self.lat0:.10f}, '
                f'{self.lon0:.10f}) scale_factor={self.scale:.9g}')

    def inverse(self, x, y):
        """Map XY (m) -> (lat, lon) in decimal degrees."""
        x, y = float(x), float(y)
        if not (math.isfinite(x) and math.isfinite(y)) or math.hypot(x, y) > MAX_LOCAL_RADIUS_M:
            raise ValueError(f'map XY ({x}, {y}) nonfinite or outside local map region')
        lon, lat = self._inv.transform(x, y)
        if not (math.isfinite(lat) and math.isfinite(lon) and -85 < lat < 85
                and -180 <= lon <= 180):
            raise ValueError(f'inverse projection gave invalid lat/lon ({lat}, {lon})')
        return lat, lon

    def forward(self, lat, lon):
        """(lat, lon) -> map XY; used only for self-checks."""
        x, y = self._fwd.transform(float(lon), float(lat))
        return x, y

    def check_origin(self, lat, lon, tol_deg=1e-7):
        """Optional configured-origin cross-check. Returns an error string or ''."""
        if lat is None or lon is None or not (math.isfinite(lat) and math.isfinite(lon)):
            return ''
        if abs(lat - self.lat0) > tol_deg or abs(lon - self.lon0) > tol_deg:
            return (f'configured map_origin_lat/lon ({lat}, {lon}) does not match '
                    f'received projector origin ({self.lat0}, {self.lon0})')
        return ''
