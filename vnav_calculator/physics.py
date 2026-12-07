from weather import WeatherInterpolator4D, fetch_atmosphere
import openap
import math
from utils import calculate_distances, calc_distance, calc_bearing, calculate_wind, get_gs, calc_coordinates_from_offset, calc_start_point
from fpln_tools import Waypoint, parse_fms_coord, coords_to_rad
import numpy as np

class VNAVPhysics():
    """object of this class is a single airplane"""
    def __init__(self, ac_type='A320', eng="CFM56-5B4", mass_kg=60000):
        self.ac_type = ac_type
        self.eng = eng
        self.mass = mass_kg
        self.g = 9.80665  #gravity | m/s^2
        self.R = 287.058  #specific gas constant for dry air | J/(kg*K)
        
        #initialize openap aircraft modules
        print(f"Loading aerodynamic database for {ac_type}...")
        self.aircraft = openap.prop.aircraft(ac_type)
        self.drag_model = openap.Drag(ac=ac_type)
        self.thrust_model = openap.thrust.Thrust(ac=ac_type, eng=eng)

    def get_density(self, t_c: float, p_hpa: float) -> float: 
        p_pa: float = p_hpa*100
        t_k: float = t_c + 273.15

        #using the ideal gas equation | kg/m^3
        return p_pa/(self.R*t_k)

    def get_tas(self, cas_kts: float, p_pa: float, t_c: float, target_mach: float = 0.78) -> float: 
        """converts calibrated airspeed (CAS) to true airspeed (TAS) in mps"""
        rho = self.get_density(t_c, p_pa)
        rho0 = 1.225 # standard sea level air density | kg/m^3
        tas_from_cas_kts = cas_kts * math.sqrt(rho0/rho) #approximation | kts
        
        t_k = t_c + 273.15
        gamma = 1.4 # ratio of specific heats for air
        
        a_mps = math.sqrt(gamma * self.R * t_k) #speed of sound | m/s
        a_kts = a_mps * 1.94384 #speed of sound | kts
        tas_from_mach_kts = target_mach * a_kts
        
        actual_tas_kts = min(tas_from_cas_kts, tas_from_mach_kts)

        return actual_tas_kts / 1.944384 # return in mps for the physics drag/thrust models

    def calculate_climb_rate(self, alt_ft: float, cas_kts: float, p_hpa: float, t_c: float) -> float:
        alt_m = alt_ft * 0.3048 # for drag model | m
        tas_mps = self.get_tas(cas_kts, p_hpa, t_c) # for drag | mps
        tas_kts = tas_mps * 1.94384 # for climb model | kts
        
        #guess a standard 2000 ft/min climb to get a baseline thrust
        predicted_roc_fpm = 2000.0
        predicted_thrust = self.thrust_model.climb(tas=tas_kts, alt=alt_ft, roc=predicted_roc_fpm)
        
        #calculate clean drag
        drag = self.drag_model.clean(mass=self.mass, tas=tas_mps, alt=alt_m)

        #calculate initial Specific Excess Power (SEP)
        # (thrust - drag) * TAS / (mass * gravity)
        dh_dt_ms_guess = ((predicted_thrust - drag) * tas_mps) / (self.mass * self.g)
        calculated_roc_fpm = dh_dt_ms_guess * 196.85
        
        actual_thrust = self.thrust_model.climb(tas=tas_kts, alt=alt_ft, roc=calculated_roc_fpm)
        
        #final SEP calculation with the perfected thrust value
        dh_dt_ms_final = ((actual_thrust - drag) * tas_mps) / (self.mass * self.g)
        vs_fpm = dh_dt_ms_final * 196.85 # mps to fpm
        
        return vs_fpm, actual_thrust, drag, tas_kts

    def calculate_descent_rate(self, alt_ft: float, cas_kts: float, p_hpa: float, t_c: float) -> float:
        alt_m = alt_ft * 0.3048 # | m
        tas_mps = self.get_tas(cas_kts, p_hpa, t_c) # | mps
        
        thrust_idle = self.thrust_model.descent_idle(tas=tas_mps, alt=alt_m) #calculating aerodynamic forces
        
        drag = self.drag_model.clean(mass=self.mass, tas=tas_mps, alt=alt_m) #calculating clean configuration drag

        #rate of climb/descent (m/s) = (thrust - drag) * TAS/(mass * gravity)
        dh_dt_ms = ((thrust_idle - drag) * tas_mps) / (self.mass * self.g)
        
        vs_fpm = dh_dt_ms * 196.85 # | fpm
        
        return vs_fpm, thrust_idle, drag, (tas_mps * 1.944) #tas | mps


#calculating the climb profile
def calculate_climb_profile(route: list[Waypoint], cumul_dists: list[float], physics_engine, weather_engine, 
                            cruise_alt_ft: float=30000, cas_kts: float=280, start_alt_ft: float=0, 
                            start_offset: float=0, is_descent: bool=False) -> tuple[list[float], list[float], list[float], list[float]]:
    """
    Integrates forward from the runway to the Top of Climb (TOC).
    Returns X (cumulative distance) and Y (altitude) arrays for Plotly.
    """
    print("Profile calculation started...")

    #initial state
    current_lat, current_lon, idx = calc_start_point(route, start_offset, cumul_dists)
    
    current_alt_ft = start_alt_ft  # starting at a preset altitude
    cumulative_dist_nm = start_offset

    #weather
    weather_lat_deg = math.degrees(current_lat)
    weather_lon_deg = math.degrees(current_lon) % 360

    u, v, t_c, p_pa = weather_engine.get_weather_at_alt(weather_lat_deg, weather_lon_deg, current_alt_ft)
    wind_tuple = calculate_wind(u, v)
    if is_descent:
        vs_fpm, thrust, drag, tas_kts = physics_engine.calculate_descent_rate(current_alt_ft, cas_kts, p_pa, t_c)
    else:
        vs_fpm, thrust, drag, tas_kts = physics_engine.calculate_climb_rate(current_alt_ft, cas_kts, p_pa, t_c)

    init_heading: float = calc_bearing((current_lat, current_lon), coords_to_rad(route[idx+1].coordinates)) #heading for the initial point
    initial_gs = get_gs(tas_kts, init_heading, wind_tuple) # heading 0 is fine for the start point

    profile_dists = [cumulative_dist_nm]
    profile_alts = [current_alt_ft]
    gs_master = [initial_gs]
    tas_master = [tas_kts]
    wind_master = [wind_tuple[0]]

    target_wp_idx = idx+1
    master_step = 0.5
    step_nm = master_step  #resolution of the calculation | nm

    while current_alt_ft < cruise_alt_ft and target_wp_idx <= len(route):

        target_wp = route[target_wp_idx]
        target_coords = (math.radians(parse_fms_coord(target_wp.coordinates[0])), 
                         math.radians(parse_fms_coord(target_wp.coordinates[1])))
        current_coords = (current_lat, current_lon)

        flight_heading_rad = calc_bearing(current_coords, target_coords) #calculate heading

        current_lat, current_lon = calc_coordinates_from_offset( #move backwards step_nm along the route
            current_coords, target_coords, step_nm
        )

        #weather
        weather_lat_deg = math.degrees(current_lat) 
        weather_lon_deg = math.degrees(current_lon) % 360

        u, v, t_c, p_pa = weather_engine.get_weather_at_alt(
            weather_lat_deg, weather_lon_deg, current_alt_ft
        )
        wind_tuple = calculate_wind(u,v)
        #wind_master.append(wind_tuple[0])

        #aerodynamics
        vs_fpm, thrust, drag, tas_kts = physics_engine.calculate_climb_rate(
            current_alt_ft, cas_kts, p_pa, t_c
        )

        gs_kts = get_gs(tas_kts, flight_heading_rad, wind_tuple)
        #gs_master.append(gs_kts)

        #core math
        dt_min = 60.0/gs_kts*step_nm # | min/nm

        delta_alt = vs_fpm * dt_min #altitude change per nm
        
        #update the aircraft's state
        current_alt_ft += delta_alt
        cumulative_dist_nm += step_nm

        #overjump check
        dist_to_target = calc_distance((current_lat, current_lon), target_coords)

        if dist_to_target <= 0.001:
            target_wp_idx += 1 
            
            step_nm = master_step 

        elif dist_to_target < step_nm:
            step_nm = dist_to_target

        else:
            step_nm = master_step
            profile_dists.append(cumulative_dist_nm)
            profile_alts.append(current_alt_ft)

            gs_master.append(gs_kts)
            tas_master.append(tas_kts)
            wind_master.append(wind_tuple[0])

    print(f"Top of Climb calculated at {cumulative_dist_nm:.1f} NM from origin.")
    
    return profile_dists, profile_alts, gs_master, wind_master, tas_master

#calculating the descent profile
def calculate_vnav_profile(route: list, cumul_dists, physics_engine, weather_engine, 
                           cruise_alt_ft: float=30000, cas_kts: float=280, start_alt_ft: float=0,
                           start_offset: float=0) -> tuple[list[float], list[float], list[float], list[float]]:
    """
    Integrates backward from the runway to the Top of Descent (TOD).
    Returns X (cumulative distance) and Y (altitude) arrays for Plotly.
    """
    print("Descent profile calculation started...")

    #initial state (at destination airfield)
    """
    dest_wp = route[-1]

    current_lat = math.radians(parse_fms_coord(dest_wp.coordinates[0]))
    current_lon = math.radians(parse_fms_coord(dest_wp.coordinates[1]))
    """
    corrected_dists = [cumul_dists[-1]-x for x in cumul_dists]

    current_lat, current_lon, idx = calc_start_point(route[::-1], start_offset, corrected_dists[::-1])

    current_alt_ft = start_alt_ft  # starting at a preset altitude
    cumulative_dist_nm = 0.0

    #weather
    weather_lat_deg = math.degrees(current_lat)
    weather_lon_deg = math.degrees(current_lon) % 360

    u, v, t_c, p_pa = weather_engine.get_weather_at_alt(weather_lat_deg, weather_lon_deg, current_alt_ft)
    wind_tuple = calculate_wind(u, v)
    vs_fpm, thrust, drag, tas_kts = physics_engine.calculate_descent_rate(current_alt_ft, cas_kts, p_pa, t_c)

    init_heading: float = calc_bearing((current_lat, current_lon), coords_to_rad(route[idx-1].coordinates)) #heading for the initial point
    initial_gs = get_gs(tas_kts, init_heading, wind_tuple) #heading 0 is fine for the start point

    profile_dists = [cumulative_dist_nm]
    profile_alts = [current_alt_ft]
    gs_master = [initial_gs]
    tas_master = [tas_kts]
    wind_master = [wind_tuple[0]]

    """
    profile_dists = [cumulative_dist_nm]
    profile_alts = [current_alt_ft]
    gs_master: list[float] = [] #ground speed list
    wind_master: list[float] = [] #winds
    """

    target_wp_idx = len(route) - idx - 1
    master_step = 0.5
    step_nm = master_step  #resolution of the calculation | nm

    while current_alt_ft < cruise_alt_ft and target_wp_idx >= 0:

        target_wp = route[target_wp_idx]
        target_coords = (math.radians(parse_fms_coord(target_wp.coordinates[0])), 
                         math.radians(parse_fms_coord(target_wp.coordinates[1])))
        current_coords = (current_lat, current_lon)

        flight_heading_rad = calc_bearing(target_coords, current_coords) #calculate heading

        current_lat, current_lon = calc_coordinates_from_offset( #move backwards step_nm along the route
            current_coords, target_coords, step_nm
        )

        #weather
        weather_lat_deg = math.degrees(current_lat)
        weather_lon_deg = math.degrees(current_lon) % 360

        u, v, t_c, p_pa = weather_engine.get_weather_at_alt(
            weather_lat_deg, weather_lon_deg, current_alt_ft
        )
        wind_tuple = calculate_wind(u,v)
        #wind_master.append(wind_tuple[0])

        #aerodynamics
        vs_fpm, thrust, drag, tas_kts = physics_engine.calculate_descent_rate(
            current_alt_ft, cas_kts, p_pa, t_c
        )

        gs_kts = get_gs(tas_kts, flight_heading_rad, wind_tuple)
        #gs_master.append(gs_kts)

        #core math
        dt_min = 60.0/gs_kts*step_nm # | min/nm

        delta_alt = -(vs_fpm * dt_min) #altitude change per nm
        
        #update the aircraft's state
        current_alt_ft += delta_alt
        cumulative_dist_nm += step_nm

        #overjump check
        dist_to_target = calc_distance((current_lat, current_lon), target_coords)

        if dist_to_target <= 0.001:
            target_wp_idx -= 1 
            
            step_nm = master_step 

        elif dist_to_target < step_nm:
            step_nm = dist_to_target

        else:
            step_nm = master_step
            profile_dists.append(cumulative_dist_nm)
            profile_alts.append(current_alt_ft)

            gs_master.append(gs_kts)
            tas_master.append(tas_kts)
            wind_master.append(wind_tuple[0])

    print(f"Top of Descent calculated at {cumulative_dist_nm:.1f} NM from destination.")
    
    return profile_dists, profile_alts, gs_master, wind_master, tas_master

def calculate_cruise_weather(route: list, cumul_dists: list[float], physics_engine, weather_engine, toc_dist: float, tod_dist: float, cruise_alt_ft: float, cas_kts: float = 280):
    """Samples weather at waypoints and mathematically interpolates it across the cruise gap."""
    start_dist: float = 0 #cumulative distance of the first point in cruise

    wpt_cruise: list[Waypoint] = [] #list of waypoints within cruise range
    i = 0
    for wpt in route:
        if toc_dist < cumul_dists[i] < tod_dist: 
            if wpt_cruise == []:
                wpt_cruise.append(route[i-1]) #adds the waypoint before toc
                start_dist = cumul_dists[i]
            wpt_cruise.append(wpt)
        if cumul_dists[i] > tod_dist:
            break
        i += 1
    wpt_cruise.append(route[i]) #adds the waypoint after tod
    end_dist = cumul_dists[i] #cumulative distance of the last waypoint in cruise

    wpts_coords_rad: list = [(np.radians(parse_fms_coord(x.coordinates[0])), np.radians(parse_fms_coord(x.coordinates[1]))) for x in wpt_cruise] # | rad

    offset_start = toc_dist - start_dist
    offset_end = end_dist - tod_dist

    toc_coords = calc_coordinates_from_offset(wpts_coords_rad[0], wpts_coords_rad[1], offset_start)
    tod_coords = calc_coordinates_from_offset(wpts_coords_rad[-1], wpts_coords_rad[-2], offset_end)

    wpts_coords_rad[0] = toc_coords
    wpts_coords_rad[-1] = tod_coords #now the list is complete: from toc to tod with all waypoints in between

    #actual math
    current_lat: float = wpts_coords_rad[0][0]
    current_lon: float = wpts_coords_rad[0][1]

    cumulative_dist_nm: float = toc_dist

    #weather
    weather_lat_deg = math.degrees(current_lat)
    weather_lon_deg = math.degrees(current_lon) % 360

    u, v, t_c, p_pa = weather_engine.get_weather_at_alt(weather_lat_deg, weather_lon_deg, cruise_alt_ft)
    wind_tuple = calculate_wind(u, v)
    vs_fpm, thrust, drag, tas_kts = physics_engine.calculate_descent_rate(cruise_alt_ft, cas_kts, p_pa, t_c)

    target_wp_idx = 1
    init_heading: float = calc_bearing((current_lat, current_lon), wpts_coords_rad[target_wp_idx]) #heading for the initial point
    initial_gs = get_gs(tas_kts, init_heading, wind_tuple) #heading 0 is fine for the start point

    cruise_dists: list[float] = [cumulative_dist_nm]
    cruise_gs: list[float] = [initial_gs]
    cruise_tas: list[float] = [tas_kts]
    cruise_wind: list[float] = [wind_tuple[0]]

    master_step = 5 
    step_nm = master_step  #resolution of the calculation | nm

    while cumulative_dist_nm < tod_dist-5:

        target_wp = wpts_coords_rad[target_wp_idx]
        target_coords = (target_wp[0], target_wp[1])
        current_coords = (current_lat, current_lon)

        flight_heading_rad = calc_bearing(current_coords, target_coords) #calculate heading

        current_lat, current_lon = calc_coordinates_from_offset( #move backwards step_nm along the route
            current_coords, target_coords, step_nm
        )

        #weather
        weather_lat_deg = math.degrees(current_lat)
        weather_lon_deg = math.degrees(current_lon) % 360

        u, v, t_c, p_pa = weather_engine.get_weather_at_alt(
            weather_lat_deg, weather_lon_deg, cruise_alt_ft
        )
        wind_tuple = calculate_wind(u,v)
        #cruise_wind.append(wind_tuple[0])

        #aerodynamics
        vs_fpm, thrust, drag, tas_kts = physics_engine.calculate_climb_rate(
            cruise_alt_ft, cas_kts, p_pa, t_c
        )

        gs_kts = get_gs(tas_kts, flight_heading_rad, wind_tuple)
        #cruise_gs.append(gs_kts)

        cumulative_dist_nm += step_nm

        #overjump check
        dist_to_target = calc_distance((current_lat, current_lon), target_coords)

        if dist_to_target <= 0.001:
            target_wp_idx += 1 
            
            step_nm = master_step 

        elif dist_to_target < step_nm:
            step_nm = dist_to_target

        else:
            step_nm = master_step
            cruise_dists.append(cumulative_dist_nm)

            cruise_gs.append(gs_kts)
            cruise_tas.append(tas_kts)
            cruise_wind.append(wind_tuple[0])

        if cumulative_dist_nm > 1180:
            pass
        

    return cruise_dists, cruise_gs, cruise_wind, cruise_tas


def get_vertical_profile(route: list[Waypoint], aircraft: VNAVPhysics, forecast_hour: int=0, cruise_alt_ft: float=30000) -> tuple[list[float], list[float], list[float], list[float], list[float], list[float]]:
    #weather
    weather_data = fetch_atmosphere(forecast_hour)
    interpolator = WeatherInterpolator4D(weather_data)
    dists, cumul_dists = calculate_distances(route)
    fpln_total_distance = cumul_dists[-1]
    print(f"Total flightplan distance: {fpln_total_distance}")

    #initial climb
    #0->10.000ft, 250kts CAS
    profile_dists_init, profile_alts_init, gs_init, wind_init, tas_init = calculate_climb_profile(
        route, cumul_dists, aircraft, interpolator, 
        cruise_alt_ft=10000, cas_kts=250, start_alt_ft=0, start_offset=0
    )
    end_of_init_cl: float = profile_dists_init[-1]

    #climb
    #10.000ft->cruise_alt_ft, 280kts CAS
    profile_dists_cl, profile_alts_cl, gs_cl, wind_cl, tas_cl = calculate_climb_profile(
        route, cumul_dists, aircraft, interpolator, 
        cruise_alt_ft, cas_kts=264, start_alt_ft=10000, start_offset=end_of_init_cl
    )
    top_of_climb: float = profile_dists_cl[-1]

    #descent
    #approach
    #10.000ft->0, 250 CAS
    profile_dists_app, profile_alts_app, gs_app, wind_app, tas_app = calculate_vnav_profile(
        route, cumul_dists, aircraft, interpolator, 
        cruise_alt_ft=10000, cas_kts=250, start_alt_ft=0, start_offset=0
    )
    start_of_app: float = profile_dists_app[-1]

    #cruise_alt_ft->10.000ft, 280kts CAS 
    profile_dists_des, profile_alts_des, gs_des, wind_des, tas_des = calculate_vnav_profile(
        route, cumul_dists, aircraft, interpolator, 
        cruise_alt_ft, cas_kts=264, start_alt_ft=10000, start_offset=start_of_app
    )

    top_of_descent: float = fpln_total_distance - profile_dists_des[-1] - start_of_app
    print(top_of_descent)

    #cruise
    cruise_dists, cruise_gs, cruise_wind, cruise_tas = calculate_cruise_weather(
        route, cumul_dists, aircraft, interpolator, 
        top_of_climb, top_of_descent, cruise_alt_ft, cas_kts=264
    )
    cruise_alts = [cruise_alt_ft] * len(cruise_dists)

    #fix edges
    profile_alts_init[-1] = 10000
    profile_alts_cl[-1] = cruise_alt_ft
    profile_alts_des[-1] = cruise_alt_ft
    profile_alts_app[-1] = 10000

    #parsing
    aligned_profile_dists_cl = [x for x in profile_dists_cl]
    aligned_profile_dists_des = [fpln_total_distance - x - start_of_app for x in profile_dists_des]
    aligned_profile_dists_app = [fpln_total_distance - x for x in profile_dists_app]

    #reverse the descent arrays so time flows normaly
    aligned_profile_dists_des = aligned_profile_dists_des[::-1]
    profile_alts_des_reversed = profile_alts_des[::-1]
    aligned_profile_dists_app = aligned_profile_dists_app[::-1]
    profile_alts_app_reversed = profile_alts_app[::-1]

    #sum up
    profile_dists: list[float] = profile_dists_init + aligned_profile_dists_cl + cruise_dists + aligned_profile_dists_des + aligned_profile_dists_app
    profile_alts: list[float] = profile_alts_init + profile_alts_cl + cruise_alts + profile_alts_des_reversed + profile_alts_app_reversed
    
    wpt_dists: list[float] = cumul_dists
    wpt_alts: list[float] = np.interp(wpt_dists, profile_dists, profile_alts)

    gs_master: list[float] = gs_init + gs_cl + cruise_gs + gs_des[::-1] + gs_app[::-1]
    tas_master: list[float] = tas_init + tas_cl + cruise_tas + tas_des[::-1] + tas_app[::-1]
    wind_master: list[float] = wind_init + wind_cl + cruise_wind + wind_des[::-1] + wind_app[::-1]

    return profile_dists, profile_alts, wpt_dists, wpt_alts, gs_master, wind_master, tas_master


def physics_initialize(route, cruise_alt_ft=30000, ac_type='A320', engine="CFM56-5B4", mass_kg=60000, forecast_hour=0):
    physics = VNAVPhysics(ac_type=ac_type, eng=engine, mass_kg=mass_kg)
    profile_dists, profile_alts, wpt_dists, wpt_alts, gs_master, wind_master, tas_master = get_vertical_profile(route, physics, cruise_alt_ft=cruise_alt_ft, forecast_hour=forecast_hour)

    return profile_dists, profile_alts, wpt_dists, wpt_alts, gs_master, wind_master, tas_master

#vis_vnav_profile(profile_dists, profile_alts, wpt_dists, wpt_alts, gs_master, wind_master)

"""
if __name__ == "__main__":
    # Initialize the engine for a 60-ton A320
    physics = VNAVPhysics(ac_type='A320', eng="CFM56-5B4", mass_kg=60000)

    #weather
    live_data = fetch_atmosphere()
    #interpolating
    interpolator = WeatherInterpolator4D(live_data)
    
    # Test conditions from your earlier 300 hPa GFS data
    test_alt = 30000        # feet
    test_cas = 280          # knots (target descent speed)
    test_pressure = 300   # Pascals (300 hPa)
    test_temp_c = -51.0     # °C (your live Windy data!)

    vs_fpm, thrust, drag, tas_kts = physics.calculate_descent_rate(
        alt_ft=test_alt, 
        cas_kts=test_cas, 
        p_hpa=test_pressure, 
        t_c=test_temp_c
    )

    print("\n--- A320 DESCENT PHYSICS AT 30,000 FT ---")
    print(f"Air Temperature:  {test_temp_c:.1f} °C")
    print(f"True Airspeed:    {tas_kts:.0f} kts")
    print(f"Idle Thrust:      {thrust:,.0f} Newtons")
    print(f"Total Drag:       {drag:,.0f} Newtons")
    print(f"Vertical Speed:   {vs_fpm:,.0f} ft/min")


    dist2, alts, wpt_d, wpt_a = calculate_vnav_profile(route, physics, interpolator)

    print(f"vnav results: {wpt_d}")

    test_altitudes: list = [] #delete
    for i in range(len(dist)):
        test_altitudes.append(35000-200*i)

    dist, cumul_dist = calculate_distances(route)
    vis_vnav_profile(cumul_dist, test_altitudes, waypoint_names, dist2, alts, wpt_d, wpt_a)
"""