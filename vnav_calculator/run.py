from fpln_tools import Waypoint, fpln_initialize
from physics import physics_initialize
from plotter import vis_vnav_profile
from three_d_renderer import three_d_initialize

filename = "DLH1FR EDDM-LGIR (06-May-2026) #1.txt"
route: list[Waypoint] = fpln_initialize(filename) #array of waypoints

profile_dists, profile_alts, wpt_dists, wpt_alts, gs_master, wind_master, tas_master = physics_initialize(route, cruise_alt_ft=35000)
gs_master[0] = 230

vis_vnav_profile(filename, route, profile_dists, profile_alts, wpt_dists, wpt_alts, gs_master, wind_master, tas_master) #draws all graphs in a browser window

three_d_initialize(filename)