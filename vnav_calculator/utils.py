import math
import numpy as np
from fpln_tools import Waypoint, parse_fms_coord, coords_to_rad

MPS_TO_KTS = 1.94384449

#preparing the WPs
def calculate_distances(route: list[Waypoint]) -> tuple[list[float], list[float]]:
    coords: list[tuple[float, float]] = [(math.radians(parse_fms_coord(x.coordinates[0])), math.radians(parse_fms_coord(x.coordinates[1]))) for x in route]
    distances: list[float] = []
    cumulative_distance: list[float] = [0]

    print("Calculating waypoint distances...")
    for i in range(len(route)-1):
        d: float = calc_distance(coords[i], coords[i+1])
        distances.append(d)

        if i == 0: cumulative_distance.append(d)
        else: cumulative_distance.append(cumulative_distance[i]+d)

    return distances, cumulative_distance

def calc_distance(origin_coords: tuple[float, float], dest_coords: tuple[float, float]) -> float: 
    """uses the Haversine formula to calculate the distance between two points on a sphere; returns a value in nm. all coordinates in radians"""
    d_lat = dest_coords[0] - origin_coords[0]
    d_lon = dest_coords[1] - origin_coords[1]
    r = 6371 #Earth's radius | km
    r_nm = r/1.852 #Earth's radius | nm

    a = math.pow(math.sin(d_lat/2), 2)+math.cos(origin_coords[0])*math.cos(dest_coords[0])*math.pow(math.sin(d_lon/2), 2)
    c = 2*math.atan2(math.sqrt(a), math.sqrt(1-a))

    d = r_nm*c

    return d

def calc_coordinates_from_offset(origin_coords: tuple[float, float], dest_coords: tuple[float, float], offset: float) -> tuple[float, float]: #offset | nm
    """calculates the coordinates of a point offset from the origin point. all coordinates in radians"""
    bearing: tuple[float, float] = calc_bearing(origin_coords, dest_coords) # | rad
    lat1, lon1 = origin_coords # | rad
    #lon1, lat1 = math.radians(lon1_deg), math.radians(lat1_deg) # | rad

    r_nm = 6371/1.852 #Earth's radius | nm
    d = offset / r_nm # | rad

    #calculate new latitude
    lat2 = math.asin(math.sin(lat1) * math.cos(d) + math.cos(lat1) * math.sin(d) * math.cos(bearing)) # | rad

    #calculate new longitude
    lon2 = lon1 + math.atan2(math.sin(bearing) * math.sin(d) * math.cos(lat1), math.cos(d) - math.sin(lat1) * math.sin(lat2)) # | rad

    return lat2, lon2

def calc_bearing(origin_lat_lon_deg: tuple[float, float], dest_lat_lon_deg: tuple[float, float]) -> float:
    """calculates the initial bearing (forward azimuth) from origin to destination;
    inputs are in radians, returns bearing in radians"""
    """Inputs: (lat, lon) in DEGREES. Returns forward azimuth in RADIANS (0 = N, pi/2 = E, clockwise)."""
    lat1, lon1 = map(math.radians, origin_lat_lon_deg)
    lat2, lon2 = map(math.radians, dest_lat_lon_deg)
    d_lon = lon2 - lon1

    y = math.sin(d_lon) * math.cos(lat2)
    x = math.cos(lat1) * math.sin(lat2) - math.sin(lat1) * math.cos(lat2) * math.cos(d_lon)
    return math.atan2(y, x) % (2 * math.pi)

def calc_start_point(route: list[Waypoint], offset: float, cumul_dists: list[float]) -> tuple[float, float, int]:
    """returns the coordinates of the point that's [offset] nm from the start of the route"""
    start_wpt_idx: int = 0
    coords_rad: list = [coords_to_rad(x.coordinates) for x in route]

    for i in range(len(route)):
        if cumul_dists[i] > offset:
            start_wpt_idx = i-1
            break

    new_offset: float = offset - cumul_dists[start_wpt_idx]
    lat, lon = calc_coordinates_from_offset(coords_rad[start_wpt_idx], coords_rad[start_wpt_idx+1], new_offset)
    return lat, lon, start_wpt_idx





def get_gs(tas_kts: float, heading_rad: float, wind: tuple[float, float]):
    """outputs the ground speed (GS) (kts) based on the travelling direction (rad) and the speed (kts) and the direction of the wind (rad)"""
    wind_speed_kts, wind_to_rad = wind
    wind_component = wind_speed_kts * math.cos(heading_rad - wind_to_rad)
    return tas_kts + wind_component

def calculate_wind(u_mps: float, v_mps: float) -> tuple:
    """calulates the wind speed in kts and direction in radians"""
    wind_speed_kts = math.hypot(u_mps, v_mps) * MPS_TO_KTS
    wind_to_rad = math.atan2(u_mps, v_mps) % (2 * math.pi)
    return wind_speed_kts, wind_to_rad






def wind_convert_to_spherical(lat, lon, sphere_radius: float=100) -> tuple:

    r_local: float = 1.001 * sphere_radius * np.cos(np.deg2rad(lat))
    x: float = r_local * np.cos(np.deg2rad(lon))
    y: float = sphere_radius * np.sin(np.deg2rad(lat))
    z: float = r_local * np.sin(np.deg2rad(lon))

    return (x,y,z)

def coord_convert_to_spherical(coordinates: list[str], sphere_radius: float=100) -> tuple:
    lat: float = parse_fms_coord(coordinates[0])
    lon: float = parse_fms_coord(coordinates[1])

    r_local: float = sphere_radius * np.cos(np.deg2rad(lat))
    x: float = r_local * np.cos(np.deg2rad(lon))
    y: float = sphere_radius * np.sin(np.deg2rad(lat))
    z: float = r_local * np.sin(np.deg2rad(lon))

    return (x,y,z)



if __name__ == "__main__":
    from fpln_tools import fpln_initialize
    filename = "AUA234 LOWW-EDDF (05-Feb-2026) #1.txt"
    route = fpln_initialize(filename)

    dists, cumul_dists = calculate_distances(route)
    print(calc_start_point(route, 51, cumul_dists))