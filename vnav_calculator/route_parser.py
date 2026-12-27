
""" parsing an existing route with altitude and speed constraints
using the Navigraph Navdata designed for the PMDG suite in P3D """

EXAMPLE = "LOWW/34 N0447F230 ADAM1D ADAMA DCT VEDER L140 ALAMU/N0472F410 DCT EPARI DCT PARAK DCT VAGEN DCT MAKED UL617 KEA UL607 GIVIS T514 XAVIS XAVI1A LGIR/27"
EXAMPLE2 = "OMDB/12R N0483F320 DAVM4G DAVMO M318 GABKO M317 RADEB N440 EMINI Z748 SRJ W32 ROVAD/N0475F340 Y4 DHN R794 NSH N39 ULDUS P574 AKUKU/N0467F360 P574 NOGBU/N0468F350 N60 KOLIB/N0466F360 N60 LOKOZ M158 LEDGI M161 MOF T793 ALOPU T173 SONIB T533 GIMON T532 NIRUT DCT 78N030E/N464F380 82N000E/M082F390 DCT PELRI/N0470F380 DCT 84N080W 81N100W 75N110W/N0465F400 70N115W/N0470F390 65N117W/N0473F410 60N118W DCT YQU DCT YDC DCT LMT J65 RBL DCT MRRLO DCT KSFO/10R"
EXAMPLE3 = "EDDF/07R N488F320 MARU6E MARUN NEMAL NEMA2W LOWW/34"
EXAMPLE4 = "UUEE/06R K0868F400 LIDR3F LIDRI T781 REPNU N858 BENIM L29 LAFAT DCT VABER DCT KORUP DCT KOMIB DCT LOHRE DCT BETEX DCT IDOSA UN857 TOLVU/N0463F390 DCT RAPOR DCT VEDUS VEDU9J LFPG/26L"

from dataclasses import dataclass
from enum import Enum
import math
import os
from pathlib import Path

local_path = os.path.dirname(__file__)
navdata_path = Path(local_path) / "navdata_2613"

class ConstraintType(str, Enum):
    AT = "AT"
    AT_OR_ABOVE = "AT_OR_ABOVE"
    AT_OR_BELOW = "AT_OR_BELOW"
    WINDOW = "WINDOW"

    def __str__(self) -> str:
        return self.name

class ProcedureType(str, Enum):
    SID = "SID"
    STAR = "STAR"
    TRANSITION = "TRANSITION"

    def __str__(self) -> str:
        return self.name

@dataclass(frozen=True, slots=True)
class AltitudeConstraint:
    kind: ConstraintType
    alt_min_ft: float | None = None
    alt_max_ft: float | None = None
    hard: bool = True

    def __str__(self) -> str:
        parts = [str(self.kind)]
        if self.alt_max_ft is not None:
            parts.append(f"{self.alt_max_ft:.0f}")
        if self.alt_min_ft is not None:
            parts.append(f"{self.alt_min_ft:.0f}")
        return " ".join(parts)

@dataclass(frozen=True, slots=True)
class SpeedConstraint:
    kind: ConstraintType
    cas_min_kts: float | None = None
    cas_max_kts: float | None = None
    hard: bool = True

    def __str__(self) -> str:
        parts = [str(self.kind)]
        if self.cas_max_kts is not None:
            parts.append(f"{self.cas_max_kts:.0f}")
        if self.cas_min_kts is not None:
            parts.append(f"{self.cas_min_kts:.0f}")
        return " ".join(parts)

@dataclass(frozen=True, slots=True)
class Procedure:
    kind: ProcedureType
    name: str
    waypoints: list[str]

    def __str__(self):
        return f"{self.kind} {self.name}"

@dataclass(slots=True)
class Waypoint:
    name: str
    lat: float
    lon: float
    alt_ft: float | None = None
    filed_alt_ft: float | None = None
    filed_tas_kts: float | None = None
    eta: float | None = None
    airway: str | None = None
    procedure: Procedure | None = None
    alt_constraint: AltitudeConstraint | None = None
    spd_constraint: SpeedConstraint | None = None

    def __str__(self) -> str:
        via = str(self.airway or self.procedure or "")
        alt_c = f"{str(self.alt_constraint):18s}" if self.alt_constraint is not None else " " * 18
        spd_c = f"{str(self.spd_constraint):10s}" if self.spd_constraint is not None else " " * 10
        alt_f = f"{self.filed_alt_ft:5.0f}" if self.filed_alt_ft is not None else " " * 5
        tas_f = f"{self.filed_tas_kts:3.0f}" if self.filed_tas_kts is not None else " " * 3

        return f"{self.name:7s} {via:6s} {alt_c} {spd_c} {alt_f} {tas_f}"


@dataclass(slots=True)
class Route:
    dep_apt: str
    arr_apt: str
    waypoints: list[Waypoint]
    init_crz_alt_ft: float
    init_crz_tas_kts: float
    sid: str | None = None
    star: str | None = None

@dataclass(slots=True)
class Runway:
    lat: float
    lon: float
    course: float
    elevation: float

@dataclass(slots=True)
class Airport:
    icao: str
    lat: float
    lon: float
    runway_in_use: str | None = None
    runways: list[Runway] | None = None


def fpln_parse(fpln: str):
    #MAIN
    waypoints: list[str] = fpln.split(" ")

    #airports
    dep_icao, dep_runway = waypoints.pop(0).split("/") #departure airport icao code and runway
    arr_icao, arr_runway = waypoints.pop(-1).split("/") #arrival airport icao code and runway
    dep_apt: Airport = init_airport(dep_icao, dep_runway)
    arr_apt: Airport = init_airport(arr_icao, arr_runway)

    #initial cruise
    init_cruise: str = waypoints.pop(0) #e.g. N0483F320
    init_crz_alt_ft, init_crz_tas_kts = convert_cruise(init_cruise)

    #sid, star
    sid = star = None
    if waypoints[0] != "DCT":
        sid: str = waypoints.pop(0) #e.g. ADAM1D

    if waypoints[-1] != "DCT":
        star: str = waypoints.pop(-1) #e.g. XAVI1A

    #waypoints
    sid_wpts: list[Waypoint] = []
    star_wpts: list[Waypoint] = []
    if sid:
        sid_wpts = sid_star(dep_apt, sid)[:-1]
    if star:
        star_wpts = sid_star(arr_apt, star)[1:]
    

    enroute_waypoints: list[Waypoint] = parse_enroute(waypoints, dep_apt, init_crz_alt_ft, init_crz_tas_kts)
    sid_wpts.extend(enroute_waypoints)
    sid_wpts.extend(star_wpts)
    wpts: list[Waypoint] = sid_wpts #all waypoints

    route = Route(dep_apt, arr_apt, wpts, init_crz_alt_ft, init_crz_tas_kts, sid=sid, star=star)
    #print(*wpts, sep='\n')
    

def sid_star(apt: Airport, procedure: str) -> list[Waypoint]:
    """takes in an airport object and the procedure's name and returns all of the fixes with their respective constraints"""
    proc: Procedure = parse_sid_star(get_sid_star(apt, procedure))
    proc_wpts: list[Waypoint] = [parse_waypoint(p, apt) for p in proc.waypoints]

    for wpt in proc_wpts:
        wpt.procedure = proc

    return proc_wpts
    

def convert_cruise(cruise: str) -> tuple[float]:
    """takes in an ICAO formatted string and returns the altitude in feet and true air speed in knots"""
    crz_alt_ft: float = float(cruise.split("F")[1])*100 #initial cruise altitude, ft
    if cruise[0] == "N": #if knots
        crz_tas_kts: float = float(cruise.split("F")[0][1:])
    elif cruise[0] == "K": #if kph
        crz_tas_kts: float = math.floor(float(cruise.split("F")[0][1:])/1.852)
    elif cruise[0] == "M": #if mach number (for ISA+0)
        crz_tas_kts: float = math.floor(float(cruise.split("F")[0][1:])*5.79)

    return crz_alt_ft, crz_tas_kts

def get_sid_star(apt: Airport, procedure: str) -> str:
    """takes in an airport object and the procedure's name and fetches that procedure in the NavData. returns a string with all of the fixes"""
    target_apt_file = navdata_path / "SIDSTARS" / f"{apt.icao}.txt" #maybe it would be better to fetch the data directly from the {apt.icao}.txt file, but i'll sleep on it
    with target_apt_file.open("r", encoding="utf-8") as f:
        search_str_sid = f"SID {procedure}"
        search_str_star = f"STAR {procedure}"
        procedure_str = ""
        flag = False
        
        #sid/star lookup
        for line in f:
            if search_str_sid in line or search_str_star in line:
                procedure_str = line
                flag = True
            if "RNW" not in procedure_str and flag:
                #for sids with mutliple runways available, e.g. EDDF.MARU6E: 
                #SID MARU6E FIX ODAGA FIX TESGA FIX ALIDI FIX MARUN
                # RNW 07C FIX DF139 FIX DF146 AT OR ABOVE 1430 SPEED 210
                # RNW 07R FIX DF140 FIX DF146 AT OR ABOVE 1430 SPEED 210
                # output for 07R -> SID MARU6E RNW 07R FIX DF140 FIX DF146 AT OR ABOVE 1430 SPEED 210 FIX ODAGA FIX TESGA FIX ALIDI FIX MARUN

                if apt.runway_in_use in line:
                    additional_part = line.strip("\n").lstrip()
                    proc_list: list = procedure_str.split("FIX", maxsplit=1)
                    procedure_str = proc_list[0] + additional_part + " FIX" + proc_list[1] #just putting the entire string back together
                    break
        
    if procedure_str is None:
        raise ValueError(f"SID/STAR {procedure} not found in {target_apt_file}")

    return procedure_str

def parse_sid_star(procedure_str: str) -> Procedure:
    """takes in a string with all of the fixes in a procedure and returns a simple procedure object with all of the properties separated"""
    #SID LANU1F RNW 16 FIX OVERFLY WW267 SPEED 205 
    #TURN LEFT DIRECT FIX WW160 FIX WW468 FIX WW470 
    #FIX WW471 FIX LANUX

    #SID KOXE1C RNW 29 TRK 291 UNTIL 1000 TURN LEFT 
    #DIRECT FIX WW296 FIX WW286 TURN LEFT DIRECT FIX WW387 
    #FIX KOXER

    #SID LEDV3C RNW 29 TRK 291 UNTIL 1000 FIX WW293 
    #FIX WW230 AT OR ABOVE 4000 FIX WW266 FIX LEDVA

    #STAR NEMA2W.ALL FIX NEMAL AT OR ABOVE 9000 FIX NIMDU AT OR BELOW 33000 AT OR ABOVE 9000 
    #FIX LIMRA AT OR ABOVE 9000 FIX GAMLI AT OR ABOVE 9000 FIX BARUG AT OR BELOW 17000 AT OR ABOVE 9000 
    #FIX WW450 AT OR ABOVE 9000 FIX BALAD AT OR ABOVE 8000

    wpts: list[str] = procedure_str.split(" ")

    kind:str = wpts.pop(0) #sid/star
    name:str = wpts.pop(0) #actual designation e.g. LANU1F
    #runway:str = proc.pop(1) #runway number

    wpts: list[str] = procedure_str.split("FIX")[1:]
    return Procedure(ProcedureType(kind), name, wpts)


def parse_waypoint(waypoint: str, apt: Airport) -> Waypoint:
    """takes in a fix identifier and a reference airport object and fetches the coordinates of a waypoint checking for duplicates 
    and picking the closest name-match to the specified airport"""
    #[' OVERFLY WW267 SPEED 205 TURN LEFT DIRECT ', ' WW160 ', ' WW468 ', ' WW470 ', ' WW471 ', ' LANUX\n']
    waypoint = waypoint.replace("OVERFLY", '').strip().strip("\n")
    name: str = waypoint.split(" ")[0] #waypoint name
    alt_constraint: AltitudeConstraint = parse_alt_constraint(waypoint)
    spd_constraint: SpeedConstraint = parse_spd_constraint(waypoint)

    fixes_file = navdata_path / "NavData" / "wpNavFIX.txt"
    with fixes_file.open("r", encoding="utf-8") as f:
        #duplicates may arise.. e.g. NEMAL
        #naive implementation of just subtracting the coordinates. subject to change
        candidates: list = [fix for fix in f if name in fix]
        #WW981                   WW981 47.950503  16.777628
        #79W07                   79W07-79.000000-107.000000

    if len(candidates) == 0:
        raise ValueError(f"{name} not found in {fixes_file}!")

    if len(candidates) > 1:
        for idx, fix in enumerate(candidates):
            fix = fix.split(" ", maxsplit=1)[1].lstrip()
            fix_lat = float(fix[5:15])
            fix_lon = float(fix[15:26].strip("\n"))
            candidates[idx] = Waypoint(name, fix_lat, fix_lon, spd_constraint=spd_constraint, alt_constraint=alt_constraint)

        best = min(candidates, key=lambda wp: ((wp.lat - apt.lat) ** 2 + (((wp.lon - apt.lon + 180.0) % 360.0) - 180.0) ** 2))
    else:
        fix = candidates[0].split(" ", maxsplit=1)[1].lstrip()
        fix_lat = float(fix[5:15])
        fix_lon = float(fix[15:26].strip("\n"))
        best = Waypoint(name, fix_lat, fix_lon, spd_constraint=spd_constraint, alt_constraint=alt_constraint)

    return best

    #   MISSING
    #transitions and approaches
    #!!!

def parse_airway(airway: str, start_fix: str, end_fix: str) -> list[Waypoint]:
    """takes in an airway identifier as well as the entry and exit points and returns all of the fixes passed between the two specified fixes including the 'edges'"""
    waypoints: list = []
    airways_file = navdata_path / "NavData" / "wpNavRTE.txt"
    with airways_file.open("r", encoding="utf-8") as f:
        lines = f.readlines()
        airway_idx: int
        start_idx: int = None
        end_idx: int = None
        for idx, line in enumerate(lines):
            #L140 003 VEDER 47.846389 17.980556
            if airway == line.split(" ")[0] and line.split(" ")[1] == "001":
                airway_idx = idx
            if airway == line.split(" ")[0] and start_fix == line.split(" ")[2]:
                start_idx = int(line.split(" ")[1])
            elif airway == line.split(" ")[0] and end_fix == line.split(" ")[2]:
                end_idx = int(line.split(" ")[1])
            if start_idx and end_idx:
                break
        
        step = 1 if start_idx<end_idx else -1
        if step == 1:
            start_idx = airway_idx+start_idx-1
            end_idx = airway_idx+end_idx
        else:
            start_idx = airway_idx+start_idx-1 #some black magic with the indexes
            end_idx = airway_idx+end_idx-2

        for idx in range(start_idx, end_idx, step): #for every waypoint on the airway between start and end fixes
            #currently runs over every waypoint including the starting one - check for duplicates later
            line = lines[idx].split(" ")
            name = line[2]
            lat = float(line[3])
            lon = float(line[4].strip("\n"))
            waypoints.append(Waypoint(name, lat, lon, airway=airway))
        return waypoints


def parse_enroute(enroute_wpts: list[str], dep_apt: Airport, init_crz_alt_ft: float, init_crz_tas_kts: float) -> list[Waypoint]:
    """takes in a list of the identifiers of all enroute fixes, a reference airport, initial cruise altitude and 
    initial cruise speed and returns a list of waypoint objects with their respective altitudes attached. supports step climbs."""
    #['ADAMA', 'DCT', 'VEDER', 'L140', 'ALAMU/N0472F410', 'DCT', 'EPARI', 'DCT', 'PARAK', 'DCT', 'VAGEN', 'DCT', 'MAKED', 'UL617', 'KEA', 'UL607', 'GIVIS', 'T514', 'XAVIS']
    raw = [wpt for wpt in enroute_wpts if wpt != "DCT"]
    waypoints: list[Waypoint] = []
    for idx, wpt in enumerate(raw):
        name = wpt.split("/")[0]

        if any(char.isdigit() for char in name) and not wpt[0].isdigit(): #if is an airway (last check for oceatic waypoints e.g. 81N100W, as they always begin with a number)
            airway = parse_airway(wpt, raw[idx-1].split("/")[0], raw[idx+1].split("/")[0])
            if waypoints and airway and waypoints[-1].name == airway[0].name:
                waypoints = waypoints[:-1]
                waypoints.extend(airway)
            else:
                waypoints.extend(airway)
        else:
            if idx + 1 < len(raw) and any(ch.isdigit() for ch in raw[idx+1].split("/")[0]) and not raw[idx+1].split("/")[0][0].isdigit(): #if there's an airway next -> skip, the waypoint will be accounted for in the airway code
                continue
            elif waypoints and name == waypoints[-1].name:
                continue
            elif wpt[0].isdigit(): #if an oceanic waypoint
                #82N000E
                #N, E -> +; W, S -> -
                lat = float(name[:2])
                lon = float(name[3:-1])
                sign_lat = name[2]
                sign_lon = name[-1]
                lat = lat if sign_lat == "N" else -lat
                lon = lon if sign_lon == "E" else -lon
                waypoints.append(Waypoint(name, lat, lon))
            else:
                waypoints.append(parse_waypoint(name, dep_apt))
    
    #step climbs
    update_step_climbs(raw, waypoints, init_crz_alt_ft, init_crz_tas_kts)

    return waypoints

def update_step_climbs(raw_wpts: list[str], waypoints: list[Waypoint], init_crz_alt_ft: float, init_crz_tas_kts: float) -> None:
    """takes in a list of 'raw' fixes in ICAO format, a list of waypoints, as well as the initial cruise altitude and speed. 
    updates all objects' attributes to represent the filed altitudes and speeds. SIDs and STARs are excluded"""
    waypoints_by_name: dict[str, Waypoint] = {wpt.name: wpt for wpt in waypoints}
    step_climbs: list[str] = [wpt for wpt in raw_wpts if "/" in wpt]
    if step_climbs == None:
        return None

    current_filed_alt: float = init_crz_alt_ft
    current_filed_tas: float = init_crz_tas_kts

    for entry in step_climbs:
        name, new_cruise = entry.split("/")
        alt, tas = convert_cruise(new_cruise)
        
        wpt: Waypoint = waypoints_by_name.get(name)
        wpt.filed_alt_ft = alt
        wpt.filed_tas_kts = tas

    #adding filed cruise flight levels
    waypoints[0].filed_alt_ft = init_crz_alt_ft
    waypoints[0].filed_tas_kts = init_crz_tas_kts
    for idx, wpt in enumerate(waypoints):
        if wpt.filed_alt_ft:
            current_filed_alt = wpt.filed_alt_ft
            current_filed_tas = wpt.filed_tas_kts
        else:
            wpt.filed_alt_ft = current_filed_alt
            wpt.filed_tas_kts = current_filed_tas

    return None

def parse_alt_constraint(waypoint: str) -> AltitudeConstraint | None:
    """takes in a raw string with a fix as well as its constraints and returns a respective object or None if no constraint exists"""
    if "AT OR ABOVE" in waypoint and "AT OR BELOW" in waypoint:
        alt_constraint_type = ConstraintType.WINDOW
        alt_max_ft = float(waypoint.split("AT OR BELOW")[1].lstrip().split(" ")[0])
        alt_min_ft = float(waypoint.split("AT OR ABOVE")[1].lstrip().split(" ")[0])
        return AltitudeConstraint(alt_constraint_type, alt_min_ft=alt_min_ft, alt_max_ft=alt_max_ft)
    elif "AT OR ABOVE" in waypoint:
        alt_constraint_type = ConstraintType.AT_OR_ABOVE
        alt_min_ft = float(waypoint.split("AT OR ABOVE")[1].lstrip().split(" ")[0])
        return AltitudeConstraint(alt_constraint_type, alt_min_ft=alt_min_ft)
    elif "AT OR BELOW" in waypoint:
        alt_constraint_type = ConstraintType.AT_OR_BELOW
        alt_max_ft = float(waypoint.split("AT OR BELOW")[1].lstrip().split(" ")[0])
        return AltitudeConstraint(alt_constraint_type, alt_max_ft=alt_max_ft)
    if "AT" in waypoint and "BELOW" not in waypoint and "ABOVE" not in waypoint:
        alt_constraint_type = ConstraintType.AT
        alt_min_ft = alt_max_ft = float(waypoint.split("AT")[1].lstrip().split(" ")[0])
        return AltitudeConstraint(alt_constraint_type, alt_min_ft=alt_min_ft, alt_max_ft=alt_max_ft)
    return None

def parse_spd_constraint(waypoint: str) -> SpeedConstraint | None:
    """takes in a raw string with a fix as well as its constraints and returns a respective object or None if no constraint exists"""
    if "SPEED" in waypoint:
        speed_constraint_kts = float(waypoint.split("SPEED")[1].lstrip().split(" ")[0]) #extracts the speed constraint
        return SpeedConstraint(ConstraintType.AT, speed_constraint_kts, speed_constraint_kts)
    return None


def init_runways(icao: str) -> list[Runway]:
    """takes in an ICAO code and returns an list of runway objects with their respective attributes
   (number, length, bearing, latitude, longitude, localizer frequency, course and threshold elevation)"""
    runways_file = navdata_path / "NavData" / "wpNavAPT.txt"
    with runways_file.open("r", encoding="utf-8") as f:
        apts = next((line for line in f if icao in line), None)

        #ZVARTNOTS               UDYZ08 12631083 40.147153  44.373294108.1008302838
        #ZVARTNOTS               UDYZ08 12631 083 40.147153  44.373294 108.10 083 02838
        #  name                   rnw  length brg    lat        lon     freq  crs  elev
        #quite neat, actually

        #todo

def init_airport(icao: str, runway_in_use: str = None) -> Airport:
    """takes in an ICAO code and optionally a runway and returns an object combining everything with the coordinates"""
    apts_file = navdata_path / "NavData" / "airports.dat"
    with apts_file.open("r", encoding="utf-8") as f:
        apt: str = next((line for line in f if icao in line), None)
        #LOWW 48.110278  16.569722
        #NFNK-18.200000-178.816111

    lat = float(apt[4:14])
    lon = float(apt[14:27])
    return Airport(icao, lat, lon, runway_in_use=runway_in_use)

fpln_parse(EXAMPLE3)