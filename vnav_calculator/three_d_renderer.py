from fpln_tools import Waypoint, fpln_initialize
from ursina import *
import math
import numpy as np
import json
from panda3d.core import LineSegs, loadPrcFileData, TransparencyAttrib
from weather import fetch_global_weather
from utils import coord_convert_to_spherical, wind_convert_to_spherical

sphere_radius: int = 100
lattice_resolution_degrees: float = 10 #determines the default grid size
grid_parent = None #placeholder
prev_resolution: float = 0 

#weather-related stuff
def create_wind_mesh(lat_array, lon_array, u_matrix, v_matrix, step=15, scale=0.015, color=color.rgba(0.0, 1.0, 0.8, 0.25)):
    lats = lat_array[::step]
    lons = lon_array[::step]
    
    U = u_matrix[::step, ::step]
    V = v_matrix[::step, ::step]

    lon_grid, lat_grid = np.meshgrid(lons, lats)

    X_start, Y_start, Z_start = wind_convert_to_spherical(lat_grid, lon_grid)

    lat_rad = np.deg2rad(lat_grid)
    lon_rad = np.deg2rad(lon_grid)

    #local east unit vector
    e_x = -np.sin(lon_rad)
    e_y = 0
    e_z = np.cos(lon_rad)

    #local north unit vector
    n_x = -np.sin(lat_rad) * np.cos(lon_rad)
    n_y = np.cos(lat_rad)
    n_z = -np.sin(lat_rad) * np.sin(lon_rad)

    # multiply u and v wind speeds with the unit vectors
    dX = (U * e_x + V * n_x) * scale
    dY = (U * e_y + V * n_y) * scale
    dZ = (U * e_z + V * n_z) * scale

    # calculate the end points
    X_end = X_start + dX
    Y_end = Y_start + dY
    Z_end = Z_start + dZ

    starts = np.column_stack((X_start.flatten(), Y_start.flatten(), Z_start.flatten()))
    ends = np.column_stack((X_end.flatten(), Y_end.flatten(), Z_end.flatten()))

    starts = np.nan_to_num(starts)
    ends = np.nan_to_num(ends)

    #linesegs save me again
    segs = LineSegs()
    segs.setThickness(1.5)
    segs.setColor(*color)

    # 3. The Etch-A-Sketch Logic: Lift pen (moveTo), Draw line (drawTo)
    for s, e in zip(starts, ends):
        segs.moveTo(s[0], s[1], s[2])
        segs.drawTo(e[0], e[1], e[2])

    wind_node = segs.create()
    
    return wind_node



#flightplan-related stuff
def fpln_middle_point(route: list[Waypoint]) -> tuple:
    anfangspunkt: tuple = route[0].coordinates
    endpunkt: tuple = route[-1].coordinates

    anf_lat = float(anfangspunkt[0])
    anf_lon = float(anfangspunkt[1])
    end_lat = float(endpunkt[0])
    end_lon = float(endpunkt[1])

    mit_lat: float = anf_lat+(end_lat-anf_lat)/2
    mit_lon: float = anf_lon+(end_lon-anf_lon)/2
    return (mit_lat, mit_lon)

def tuple2vec3(tup: tuple) -> Vec3:
    return Vec3(*(float(el) for el in tup))


#3d stuff
#grid sphere
def create_grid_sphere(resolution_value: float) -> None:      
    global grid_parent
    grid_parent = Entity()

    res: float = max(0.1, float(resolution_value))
    lat_segments: int = int(180 / res)
    lon_segments: int = int(360 / res)
    mega_verts: list = []

    for i in range(lat_segments + 1):
        lat = -90 + (180 / lat_segments) * i
        r_ring = sphere_radius * np.cos(np.deg2rad(lat))
        y = sphere_radius * np.sin(np.deg2rad(lat))
    
        verts: list = []
        res_circle: int = 60
        for j in range(res_circle + 1):
            angle = (360 / res_circle) * j
            x = r_ring * np.cos(np.deg2rad(angle))
            z = r_ring * np.sin(np.deg2rad(angle))
            verts.append((x, y, z))
        mega_verts.extend(verts)

    for i in range(lon_segments):
        lon = (360 / lon_segments) * i
        
        verts: list = []
        res_semicircle: int = 60
        for j in range(res_semicircle + 1):
            lat = -90 + (180 / res_semicircle) * j       
            r_local = sphere_radius * np.cos(np.deg2rad(lat))
            x = r_local * np.cos(np.deg2rad(lon))
            y = sphere_radius * np.sin(np.deg2rad(lat))
            z = r_local * np.sin(np.deg2rad(lon))
            verts.append((x, y, z))
        mega_verts.extend(verts)

    Entity(model=Mesh(vertices=mega_verts, mode='line', thickness=1), 
           color='#555555', 
           parent=grid_parent)

def draw_highlight_ring(lat, radius, col):
    verts: list = []
    r = radius * np.cos(np.deg2rad(lat))
    y = radius * np.sin(np.deg2rad(lat))
    for j in range(61):
        a = np.deg2rad((360/60)*j)
        verts.append((r*np.cos(a), y, r*np.sin(a)))
    Entity(model=Mesh(vertices=verts, mode='line', thickness=4), 
           color=col)

def draw_highlight_line(lon, radius, col):
    verts = []
    lon_rad = np.deg2rad(lon)
    for j in range(61):
        lat = np.deg2rad(-90 + (180/60)*j)
        r = radius * np.cos(lat)
        verts.append((r*np.cos(lon_rad), radius*np.sin(lat), r*np.sin(lon_rad)))
    Entity(model=Mesh(vertices=verts, mode='line', thickness=4), 
           color=col)

def convert_fov(fov: float) -> float:
    if fov < 10: return 0.5
    elif fov < 30: return 1
    elif fov < 60: return 2
    elif fov < 150: return 5
    else: return 10

#sphere of points
def create_point_sphere() -> None:
    verts: list = []
    colors: list = []
    step = lattice_resolution_degrees

    #vertical loop/latitude
    for phi_deg in range(0, 181, step):
        phi_rad = math.radians(phi_deg)
    
        #horizontal loop/longitude
        for theta_deg in range(0, 360, step):
            theta_rad = math.radians(theta_deg)
        
            #coordinates
            x = sphere_radius * math.sin(phi_rad) * math.cos(theta_rad)
            y = sphere_radius * math.sin(phi_rad) * math.sin(theta_rad)
            z = sphere_radius * math.cos(phi_rad)
            verts.append((x, y, z))

            #colors
            if phi_deg == 90 or theta_deg == 0 or theta_deg == 180:
                colors.append(color.cyan)
            else:
                colors.append(color.white50)

    point_cloud = Entity(model=Mesh(vertices=verts, colors=colors, mode='point', thickness=2))

def load_countries(radius = 100, filename='countries.json') -> None:
    try:
        with open(filename, 'r') as f:
            data = json.load(f)
    except FileNotFoundError:
        print(f"Error: Could not find {filename}")
        return

    #literally nothing else works. I don't know if there's a way to make it work with native Ursina stuff
    #without overhanging lines or eggregious performance. linesegs are cool though. C++ rules

    #linesegs setup
    ls = LineSegs()
    ls.setThickness(1.0)
    ls.setColor(0.65, 0.65, 0.65, 0.6)
    
    print("Generating country borders...")
    def process_ring(coords):
        first_point = coords[0]
        
        #convert first point
        rad_lat = np.deg2rad(first_point[1])
        rad_lon = np.deg2rad(first_point[0])
        x = radius * np.cos(rad_lat) * np.cos(rad_lon)
        y = radius * np.sin(rad_lat)
        z = radius * np.cos(rad_lat) * np.sin(rad_lon)
        
        ls.moveTo(x, y, z)

        for i in range(1, len(coords)):
            p_curr = coords[i]
            p_prev = coords[i-1]

            #date line fix
            if abs(p_curr[0] - p_prev[0]) > 180:
                rad_lat = np.deg2rad(p_curr[1])
                rad_lon = np.deg2rad(p_curr[0])
                nx = radius * np.cos(rad_lat) * np.cos(rad_lon)
                ny = radius * np.sin(rad_lat)   
                nz = radius * np.cos(rad_lat) * np.sin(rad_lon)
                ls.moveTo(nx, ny, nz)
                continue

            rad_lat = np.deg2rad(p_curr[1])
            rad_lon = np.deg2rad(p_curr[0])
            x = radius * np.cos(rad_lat) * np.cos(rad_lon)
            y = radius * np.sin(rad_lat)
            z = radius * np.cos(rad_lat) * np.sin(rad_lon)
            
            ls.drawTo(x, y, z)

    for feature in data['features']:
        geom = feature['geometry']
        if geom['type'] == 'Polygon':
            for ring in geom['coordinates']:
                process_ring(ring)       
        elif geom['type'] == 'MultiPolygon':
            for polygon in geom['coordinates']:
                for ring in polygon:
                    process_ring(ring)

    node = ls.create()
    
    borders_entity = Entity(name="borders_fixed")
    borders_entity.attachNewNode(node) 
    print("Borders loaded successfully!")


##########################################################################################################################################################################

def three_d_initialize(filename: str) -> None:
    try:
        route: list[Waypoint] = fpln_initialize(filename)
    except FileNotFoundError:
        print(f"Error: Could not find {filename}")
        raise(FileNotFoundError)

    #panda3d screen settings
    loadPrcFileData('', 'undecorated 1')    #removes borders
    loadPrcFileData('', 'sync-video 0')      #set to 0 to unlock FPS, 1 to cap at 144Hz (with Vsync)
    loadPrcFileData('', 'win-fixed-size 1')  #prevents accidental resizing
    loadPrcFileData('', 'clock-mode m_absolute') #forces the internal clock to match the monitor exactly


    #initialize the window
    name_split = filename.split(' ')
    fpln_name: str = name_split[0] + ' ' + name_split[1]
    #app = Ursina(title=fpln_name, borderless=True, fullscreen=False, size=(2880, 1920), position=(0,0)) #demo
    app = Ursina(title=fpln_name, borderless=False, fullscreen=False)
    window.color = color.black

    """
    #ui
    Text(text='Grid Resolution (deg)', position=(-.57, 0.48), scale=1)
    lattice_resolution_degrees = Slider(
        min=0.1, 
        max=20, 
        default=10, 
        step=0.1, 
        y=0.4, 
        x=-0.7, 
        dynamic=True
    )
    """

    #OBJECTS
    #create lattice
    create_grid_sphere(lattice_resolution_degrees)
    accent_color = color.rgba(255, 0, 0, 0.3) #reddish
    draw_highlight_line(0, 1.0001*sphere_radius, accent_color)
    draw_highlight_ring(0, 1.0001*sphere_radius, accent_color)
    draw_highlight_line(180, 1.0001*sphere_radius, accent_color)
    prev_resolution = lattice_resolution_degrees

    #create mesh sphere
    Entity(
            model='sphere', 
            color='#151515',
            scale=(sphere_radius * 2) * 0.988
        )

    #load country outlines
    load_countries(sphere_radius)

    #route
    waypoints: list = []
    for wpt in route:
        waypoints.append(coord_convert_to_spherical(wpt.coordinates))
    Entity(model=Mesh(vertices=waypoints, mode='line', thickness=5),color=color.white)

    #instanciate points on waypoint positions
    sphere_model = load_model('sphere')
    for pos in waypoints:
        Entity(
            model=copy(sphere_model),
            position=pos,
            scale=0.3,
            color=color.green,
        )

    #create text for the waypoints
    for wpt in route:
        pos = coord_convert_to_spherical(wpt.coordinates)
        offset_factor = 1 
        label_pos = (pos[0] * offset_factor, pos[1] * offset_factor+1, pos[2] * offset_factor)

        Text(
            text=wpt.name,      # Der Text, der angezeigt werden soll
            position=label_pos,  # Die berechnete 3D-Position
            parent=scene,        # WICHTIG: Damit es im 3D-Raum ist, nicht auf dem UI
            scale=20,             # Größe anpassen (bei Radius 100 muss der Text größer sein)
            color=color.yellow,
            billboard=True,      # Dreht sich immer zur Kamera
            origin=(0, -0.1)        # Zentriert den Text am Punkt
        )

    #creating object for the middle point for proper camera snapping
    #midpoint_coord: Vec3 = tuple2vec3(coord_convert_to_spherical(fpln_middle_point(route)))
    #middle = Entity(model='sphere', position=midpoint_coord, scale=Vec3(1,1,1), color=color.red)


    #wind
    """
    850 hPa (~FL050), 700 hPa (~FL100), 500 hPa (~FL180), 300 hPa (~FL300), 250 hPa (~FL340), 200 hPa (~FL390)
    """
    pressure_level = "300 mb"
    forecast_hour = 0

    wind_data = fetch_global_weather(pressure_level, forecast_hour)

    u_matrix = wind_data['u'].values # 2D NumPy array of U winds
    v_matrix = wind_data['v'].values # 2D NumPy array of V winds
    lats = wind_data.latitude.values # 1D array of latitudes (at 0.25 degree intervals)
    lons = wind_data.longitude.values # 1D array of longitudes


    wind_graphics_node = create_wind_mesh(lats, lons, u_matrix, v_matrix, step=5, scale=0.1, color=color.rgba(1.0, 0.0, 0.7, 0.35))

    wind_layer = Entity()
    wind_layer.attachNewNode(wind_graphics_node)
    wind_layer.setTransparency(TransparencyAttrib.MAlpha)

    #example forecast layer
    """
    wind_data = fetch_global_weather(pressure_level, 6)

    u_matrix = wind_data['u'].values # 2D NumPy array of U winds
    v_matrix = wind_data['v'].values # 2D NumPy array of V winds
    lats = wind_data.latitude.values # 1D array of latitudes (at 0.25 degree intervals)
    lons = wind_data.longitude.values # 1D array of longitudes


    wind_graphics_node = create_wind_mesh(lats, lons, u_matrix, v_matrix, step=5, scale=0.1, color=(1.0, 1.0, 0.0, 0.25))

    wind_layer2 = Entity()
    wind_layer2.attachNewNode(wind_graphics_node)
    """


    #camera
    cam = EditorCamera()
    camera.orthographic = True
    camera.fov = 300
    prev_fov = camera.fov
    camera.position = (0, 0, -150)



    def update():
        global prev_resolution, grid_parent, prev_fov

        if abs(camera.fov-prev_fov) > 1:
            new_resolution: float = convert_fov(camera.fov)
            prev_fov = camera.fov

            if new_resolution != prev_resolution:
                if grid_parent:
                    destroy(grid_parent)

                create_grid_sphere(new_resolution)
                prev_resolution = new_resolution

        """
        # Only do work if the slider value has CHANGED
        if lattice_resolution_degrees.value != prev_resolution:
        
            # 1. Destroy the old parent
            if grid_parent:
                destroy(grid_parent)
            # 2. Create the new one
            create_grid_sphere(lattice_resolution_degrees.value)
            # 3. Update the tracker
            prev_resolution = lattice_resolution_degrees.value
        """


    #run the app
    EditorCamera()
    app.run()