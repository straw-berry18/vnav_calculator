from herbie import Herbie
import xarray as xr
from datetime import datetime, timedelta
import os
import scipy
import numpy as np
import warnings
from fpln_tools import Waypoint, parse_fms_coord

#mute library warnings
warnings.filterwarnings("ignore", category=UserWarning)
warnings.filterwarnings("ignore", category=FutureWarning)


#DOWNLOADING AND LOADING THE WEATHER

#local_path = "C://Users//nstup//source//repos//vnav_calculator//vnav_calculator"
local_path = os.path.dirname(__file__)

def get_gfs_time():
    now = datetime.now() - timedelta(hours=4)
    run_hour = (now.hour // 6) * 6
    safe_run = now.replace(hour=run_hour, minute=0, second=0, microsecond=0)
    return safe_run

run_time = get_gfs_time()
time_crop: str = str(run_time).replace(":", "")


def fetch_global_weather(pressure_level: str, forecast_hour: int):
    run_time = get_gfs_time()
    time_crop: str = str(run_time).replace(":", "")

    """downloads and parses global U and V wind vectors, temperature and hgt maps"""
    latest: bool = is_latest(pressure_level, forecast_hour)

    if not latest:
        for attempt in range(2):
            print(f"Connecting to NOAA AWS for +{forecast_hour}h data at {pressure_level}...")
    
            H = Herbie(
                date=run_time,        # Automatically finds the most recent model run (00z, 06z, 12z, 18z)
                model='gfs',          # Global Forecast System
                product='pgrb2.0p25', # Highest resolution (0.25 degrees)
                fxx=forecast_hour     # 0 = Live, 6 = +6 hours, etc.
            )

            if H.grib is None:
                if attempt < 2:
                    print(f"!!! GFS Data for {run_time} is not available yet !!!")
                    print(f"Initiating fallback to the previous model run...")

                    run_time -= timedelta(hours=6)
                    forecast_hour += 6
                    continue
                else:
                    raise FileNotFoundError("Weather download failed")


            #UGRD = U-component (East/West) | mps
            #VGRD = V-component (North/South) | mps
            #TMP = Temperature | K
            #HGT = Geopotential Height | gpm
            search_string = f":(UGRD|VGRD|TMP|HGT):{pressure_level}:"
            ds = H.xarray(search_string)

            #convert the measurements for openAP
            ds['t_celsius'] = ds['t']-273.15
            ds['hgt_ft'] = ds['gh']*3.28084

            #save the file
            file_name = f"global_weather_{pressure_level}_{time_crop}+{forecast_hour}.nc"
            ds.to_netcdf(file_name)

            print(f"Data successfully saved to {file_name}!")
    
            return ds

    else: #if latest -> load file from drive
        try:
            print("Necessary data found locally!")
            filename: str = f"global_weather_{pressure_level}_{time_crop}+{forecast_hour}.nc"
            ds = xr.open_dataset(filename, engine="netcdf4")
            print(f"Data loaded successfully from {filename}!")

            return ds
        except Exception as E:
            print(E)

def is_latest(pressure_level, forecast_hour) -> bool: 
    """checks if the latest data is already downloaded"""
    dir_list = os.listdir(local_path)

    if f"global_weather_{pressure_level}_{time_crop}+{forecast_hour}.nc" in dir_list:
        return True
    else: return False

def fetch_atmosphere(forecast_hour=0):
    """
    850 hPa (~FL050)
    700 hPa (~FL100)
    500 hPa (~FL180)
    400 hPa (~FL250)
    300 hPa (~FL300)
    250 hPa (~FL340)
    200 hPa (~FL390)
    """
    levels: list[str] = ["200 mb", "250 mb", "300 mb", "400 mb", "500 mb", "700 mb", "850 mb"]
    layer_list: list = []
    latest: bool = is_latest_atmo(forecast_hour)

    if not latest:
        for lvl in levels:
            print(f"Fetching level {lvl}...")
            ds_lvl = fetch_global_weather(lvl, forecast_hour)
            layer_list.append(ds_lvl)

        combined_ds = xr.concat(layer_list, dim="isobaricInhPa")

        file_name: str = f"atmosphere_4d_{time_crop}+{forecast_hour}.nc"
        combined_ds.to_netcdf(file_name)
        print(f"Data successfully saved to {file_name}!")

        return combined_ds

    else: #if latest -> load from drive
        try:
            print("Necessary atmospheric data found locally!")
            filename: str = f"atmosphere_4d_{time_crop}+{forecast_hour}.nc"
            ds = xr.open_dataset(filename, engine="netcdf4")
            print(f"Data loaded successfully from {filename}!")

            return ds
        except Exception as E:
            print(E)

def is_latest_atmo(forecast_hour) -> bool:
    dir_list = os.listdir(local_path)

    if f"atmosphere_4d_{time_crop}+{forecast_hour}.nc" in dir_list:
        return True
    else: return False


#INTERPOLATING
""" 
class WeatherInterpolator(): #deprecated
    def __init__(self, weather_data):
        #separated numpy arrays
        #1D
        original_lats = weather_data.latitude.values

        lats = original_lats[::-1]
        lons = weather_data.longitude.values

        #2D
        u = weather_data['u'].values[::-1, :]
        v = weather_data['v'].values[::-1, :]
        t = weather_data['t_celsius'].values[::-1, :]
        hgt = weather_data['hgt_ft'].values[::-1, :]

        #interpolators
        coords = (lats, lons)
        self.interp_u = scipy.interpolate.RegularGridInterpolator(coords, u)
        self.interp_v = scipy.interpolate.RegularGridInterpolator(coords, v)
        self.interp_t = scipy.interpolate.RegularGridInterpolator(coords, t)
        self.interp_hgt = scipy.interpolate.RegularGridInterpolator(coords, hgt)

    def get_weather(self, lat: float, lon: float) -> tuple:
        coords: np.array = [[lat, lon]]

        #laesst sich ganz gscheid ueber __call__ aufrufen
        U = float(self.interp_u(coords)[0])
        V = float(self.interp_v(coords)[0])
        T = float(self.interp_t(coords)[0])
        HGT = float(self.interp_hgt(coords)[0])

        return (U, V, T, HGT)
"""

class WeatherInterpolator4D():
    def __init__(self, atmosphere):
        #separated numpy arrays
        #1D
        original_lats = atmosphere.latitude.values

        self.lats = original_lats[::-1]
        self.lons = atmosphere.longitude.values
        self.levels = atmosphere.isobaricInhPa.values[::-1]

        #syntax: [level_flip, lat_flip, lon_stay]
        u_cube = atmosphere['u'].values[::-1, ::-1, :]
        v_cube = atmosphere['v'].values[::-1, ::-1, :]
        t_cube = atmosphere['t_celsius'].values[::-1, ::-1, :]
        h_cube = atmosphere['hgt_ft'].values[::-1, ::-1, :]

        #interpolators
        coords = (self.levels, self.lats, self.lons)
        self.interp_u = scipy.interpolate.RegularGridInterpolator(coords, u_cube)
        self.interp_v = scipy.interpolate.RegularGridInterpolator(coords, v_cube)
        self.interp_t = scipy.interpolate.RegularGridInterpolator(coords, t_cube)
        self.interp_hgt = scipy.interpolate.RegularGridInterpolator(coords, h_cube)

    def get_weather(self, p_level: float, lat: float, lon: float) -> tuple: 
        """returns (U, V, T, HGT) for specific coordinates and pressure level"""
        coords: np.array = [[p_level, lat, lon]]

        #laesst sich ganz gscheid ueber __call__ aufrufen
        U = float(self.interp_u(coords)[0])
        V = float(self.interp_v(coords)[0])
        T = float(self.interp_t(coords)[0])
        HGT = float(self.interp_hgt(coords)[0])

        return (U, V, T, HGT)

    def get_pressure_at_alt(self, lat: float, lon: float, alt: float) -> float:
        """recovers the pressure level from a given altitude"""
        points = [[lvl, lat, lon] for lvl in self.levels] 
        h_at_levels = self.interp_hgt(points) #gets the heights at all pressure levels

        p_level = np.interp(alt, h_at_levels, self.levels)
        return float(p_level)

    def get_weather_at_alt(self, lat: float, lon: float, alt: float) -> tuple: 
        """the only thing that needs to be called"""
        p_level: float = self.get_pressure_at_alt(lat, lon, alt)

        u,v,t,hgt = self.get_weather(p_level, lat, lon)
        return (u, v, t, p_level) #returns both the wind components, temperature, as well as pressure for a given altitute and coordinates


#generating flightplan weather
def get_weather_at_waypoint(waypoint: Waypoint, interpolator: WeatherInterpolator4D) -> float:
    coords = (parse_fms_coord(waypoint.coordinates[0]), parse_fms_coord(waypoint.coordinates[1]))

    u,v,t_c,p_hpa = interpolator.get_weather_at_alt(coords[0], coords[1], waypoint.altitude)

    return u, v, t_c, p_hpa

def get_flightplan_weather(route: list[Waypoint], interpolator: WeatherInterpolator4D) -> list[tuple]:
    return [get_weather_at_waypoint(x, interpolator) for x in route]

"""
if __name__ == "__main__":
    #get live data
    live_data = fetch_global_weather(pressure_level="300 mb", forecast_hour=0)
    print("\nLive Data Extracted!")
    print(live_data)
    
    #get forecast data
    forecast_data = fetch_global_weather(pressure_level="300 mb", forecast_hour=6)
    print("\nForecast Data Extracted!")
    print(forecast_data)
    
    print("\n--- Data Ready for OpenAP ---")
    # The data is stored in a 2D matrix (Latitude x Longitude)
    
    # Example: Get the live U and V vectors exactly over Vienna (Lat 48.0, Lon 16.5)
    vienna = live_data.sel(longitude=16.5, latitude=48.0, method='nearest')
    
    u_vector = float(vienna.u)
    v_vector = float(vienna.v)
    
    print(f"U-Wind: {u_vector:.2f} m/s")
    print(f"V-Wind: {v_vector:.2f} m/s")
    print(f"Temperature: {float(vienna.t_celsius):.2f} °C")
    print(f"True Altitude: {float(vienna.hgt_ft):.0f} ft")

    if 'isobaricInhPa' in live_data.coords:
        print(f"Actual Pressure Level: {float(live_data.isobaricInhPa)} hPa")
    else:
        print("Coordinates in file:", list(live_data.coords))

    #interpolating
    interpolator = WeatherInterpolator4D(live_data)
    test = interpolator.get_weather("220 mb", 48.1, 16.6)

    print(test[0], test[1], test[2], test[3])
""" 

if __name__ == "__main__":
    from fpln_tools import Waypoint, fpln_initialize
    live_data = fetch_atmosphere()
    filename = "WZZ7862 LOWW-UDYZ (08-Feb-2026) #1.txt"
    route: list[Waypoint] = fpln_initialize(filename) #array of waypoints
    
    #interpolating
    interpolator = WeatherInterpolator4D(live_data)
    test = interpolator.get_weather(220, 48.1, 16.6)

    #print(test[0], test[1], test[2], test[3], interpolator.get_pressure_at_alt(48.1, 16.6, 36232))
    #print(interpolator.get_weather_at_alt(48.1, 16.6, 35522))

    print(get_flightplan_weather(route, interpolator))
    