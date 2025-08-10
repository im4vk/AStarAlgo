from __future__ import annotations

# Minimal city database: name -> (latitude, longitude) in degrees
CITY_LATLON: dict[str, tuple[float, float]] = {
    # Americas
    "new york": (40.7128, -74.0060),
    "los angeles": (34.0522, -118.2437),
    "san francisco": (37.7749, -122.4194),
    "chicago": (41.8781, -87.6298),
    "toronto": (43.651070, -79.347015),
    "mexico city": (19.4326, -99.1332),
    "sao paulo": (-23.5505, -46.6333),
    "buenos aires": (-34.6037, -58.3816),
    # Europe
    "london": (51.5074, -0.1278),
    "paris": (48.8566, 2.3522),
    "berlin": (52.5200, 13.4050),
    "rome": (41.9028, 12.4964),
    "madrid": (40.4168, -3.7038),
    "amsterdam": (52.3676, 4.9041),
    "dublin": (53.3498, -6.2603),
    "oslo": (59.9139, 10.7522),
    # Asia
    "tokyo": (35.6762, 139.6503),
    "beijing": (39.9042, 116.4074),
    "shanghai": (31.2304, 121.4737),
    "seoul": (37.5665, 126.9780),
    "hong kong": (22.3193, 114.1694),
    "singapore": (1.3521, 103.8198),
    "mumbai": (19.0760, 72.8777),
    "delhi": (28.7041, 77.1025),
    "bangkok": (13.7563, 100.5018),
    # Oceania
    "sydney": (-33.8688, 151.2093),
    "melbourne": (-37.8136, 144.9631),
    "auckland": (-36.8485, 174.7633),
    # Africa
    "cairo": (30.0444, 31.2357),
    "lagos": (6.5244, 3.3792),
    "nairobi": (-1.2921, 36.8219),
    "capetown": (-33.9249, 18.4241),
}


def lookup_city(name_or_coords: str) -> tuple[float, float]:
    """Parse a city name or "lat,lon" string into (lat, lon) degrees.

    Examples:
        "London" -> (51.5074, -0.1278)
        "51.5,-0.12" -> (51.5, -0.12)
    """
    key = name_or_coords.strip().lower()
    if key in CITY_LATLON:
        return CITY_LATLON[key]

    # try coordinates form
    if "," in key:
        a, b = key.split(",", 1)
        try:
            lat = float(a.strip())
            lon = float(b.strip())
            return lat, lon
        except ValueError as exc:
            raise ValueError(
                f"Could not parse coordinates from '{name_or_coords}'."
            ) from exc

    raise KeyError(f"Unknown city or coordinate string: {name_or_coords}")


