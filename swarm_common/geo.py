"""Flat-earth-approximation geometry helpers shared by the mission scripts."""

import math

EARTH_RADIUS_M = 6371000.0


def haversine_m(lat1, lon1, lat2, lon2):
    dlat = math.radians(lat2 - lat1)
    dlon = math.radians(lon2 - lon1)
    a = (math.sin(dlat / 2) ** 2 +
         math.cos(math.radians(lat1)) * math.cos(math.radians(lat2)) * math.sin(dlon / 2) ** 2)
    return EARTH_RADIUS_M * 2 * math.atan2(math.sqrt(a), math.sqrt(1 - a))


def bearing_deg(lat1, lon1, lat2, lon2):
    dlon = math.radians(lon2 - lon1)
    la1, la2 = math.radians(lat1), math.radians(lat2)
    y = math.sin(dlon) * math.cos(la2)
    x = math.cos(la1) * math.sin(la2) - math.sin(la1) * math.cos(la2) * math.cos(dlon)
    return math.degrees(math.atan2(y, x)) % 360.0


def project(lat, lon, bearing, dist_m):
    br = math.radians(bearing)
    la1 = math.radians(lat)
    ad = dist_m / EARTH_RADIUS_M
    la2 = math.asin(math.sin(la1) * math.cos(ad) + math.cos(la1) * math.sin(ad) * math.cos(br))
    lo2 = math.radians(lon) + math.atan2(math.sin(br) * math.sin(ad) * math.cos(la1),
                                          math.cos(ad) - math.sin(la1) * math.sin(la2))
    return math.degrees(la2), math.degrees(lo2)


def latlon_to_local(lat, lon, ref_lat, ref_lon):
    """Flat-earth approx: +x = east, +y = north, meters."""
    x = (lon - ref_lon) * 111320 * math.cos(math.radians(ref_lat))
    y = (lat - ref_lat) * 111320
    return x, y


def local_to_latlon(x, y, ref_lat, ref_lon):
    lat = ref_lat + y / 111320
    lon = ref_lon + x / (111320 * math.cos(math.radians(ref_lat)))
    return lat, lon


def gps_to_gz(lat, lon, origin_lat, origin_lon):
    """Local coords relative to the gz world's own <spherical_coordinates> origin."""
    return ((lon - origin_lon) * 111320 * math.cos(math.radians(origin_lat)),
            (lat - origin_lat) * 111320)
