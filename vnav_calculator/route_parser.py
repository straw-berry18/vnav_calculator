
""" parsing an existing route with altitude and speed constraints
using the Navigraph Navdata designed for the PMDG suite in P3D """

from dataclasses import dataclass
from collections import defaultdict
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
    number: str
    lat: float
    lon: float
    course: float
    elevation: float
    loc_freq: float | None = None

@dataclass(slots=True)
class Airport:
    icao: str
    lat: float
    lon: float
    runways: list[Runway]
    elevation_ft: float
    runway_in_use: str | None = None


#NAVDATA LOADING
@dataclass(slots=True)
class AirwayLeg:
    sequence: int
    fix_name: str
    lat: float
    lon: float

@dataclass
class Navdata:
    root: Path
    fixes: dict[str, list[tuple[float, float]]] #dict with all of the fixes' and vor/ndb/adf names as keys and koordinates as values (from wpNavFIX.txt and wpNavAID.txt)
    airways: dict[str, list[AirwayLeg]] #dict of all airways with identifiers as keys and all of the fixes as values (from wpNavRTE.txt)
    airports: dict[str, tuple[float, float, float]] #dict of all airports with ICAO codes as keys and their coodrinates and elevations as values (from ARPT_RWY.dat)
    runways: dict[str, list[Runway]] #dict of all runways with ICAO codes as keys and a list of runways as values

    @classmethod
    def from_dir(cls, root: Path) -> "Navdata":
        nav_dir = root / "NavData"
        airports, runways = cls._load_airports_and_runways(nav_dir / "ARPT_RWY.dat")
        return cls(
            root=root, 
            fixes=cls._load_fixes(nav_dir / "wpNavFIX.txt", nav_dir / "wpNavAID.txt"),
            airways=cls._load_airways(nav_dir / "wpNavRTE.txt"),
            airports=airports,
            runways=runways
        )

    @staticmethod
    def _load_fixes(fixes_path: Path, aid_path: Path) -> dict[str, list[tuple[float, float]]]:
        fixes: dict[str, list[tuple[float, float]]] = defaultdict(list)
        with fixes_path.open("r", encoding="utf-8") as f:
            for line in f:
            #WW981                   WW981 47.950503  16.777628
            #79W07                   79W07-79.000000-107.000000
                if not line:
                    continue
                fix = line.split(" ", maxsplit=1)[1].lstrip()
                name: str = line.split(" ")[0]
                fix_lat = float(fix[5:15])
                fix_lon = float(fix[15:26].strip("\n"))

                fixes[name].append((fix_lat, fix_lon))

        with aid_path.open("r", encoding="utf-8") as f:
            for line in f:
            #AITUTAKI                AI   NDB -18.824800-159.773433320.00N
            #TEN CEL AV CESAR BOMBONAIUB  ILSD-18.872167 -48.221000109.30T
            #         [0:24]      [24:29][29:33] [33:43]    [43:54] [54:60][61]
            #          name         id    type    lat         lon    freq   ?
                if not line:
                    continue
                name, aid_type, fix_lat, fix_lon, freq = [line[24:29], line[29:33], float(line[33:43]), float(line[43:54]), float(line[54:60])]

                fixes[name.strip()].append((float(fix_lat), float(fix_lon)))

        return dict(fixes)

    @staticmethod
    def _load_airports_and_runways(path: Path) -> tuple[dict[str, tuple[float, float, float]], dict[str, list[Runway]]]:
        airports: dict[str, tuple[float, float, float]] = {}
        runways: dict[str, list[Runway]] = defaultdict(list)

        with path.open("r", encoding="utf-8") as f:
            #AP;EDDF;FRANKFURT/MAIN          ;50.033306;8.570456;363
            #RW;07C;50.032617;8.534631;363;11055;066;066;13123
            #RW;07L;50.037056;8.497078;363;11030;066;066;9186
            #RW;07R;50.027542;8.534175;363;11095;066;066;13123
            #RW;18;50.034169;8.525931;363;0;176;176;13123
            #RW;25C;50.045128;8.586981;363;11155;246;246;13123
            #RW;25L;50.040053;8.586531;363;11115;246;246;13123
            #RW;25R;50.045825;8.533717;363;11135;246;246;9186
            #FS;07R;50.027508;8.533969;364;11095;067;067;13102
            #FS;07C;50.032612;8.534585;364;11055;067;067;13099
            #FS;18;50.034420;8.525882;364;0;177;177;13123
            #FS;25L;50.040020;8.586417;364;11115;247;247;13102
            #FS;25C;50.045124;8.587026;364;11155;247;247;13099
            current_icao: str = ""
            for line in f:
                if not line:
                    continue

                key: str = line.split(";")[0]
                if key == "AP":
                    _, icao, name, lat, lon, elev_ft = line.split(";")
                    airports[icao] = (float(lat), float(lon), float(elev_ft))
                    current_icao = icao
                    continue
                elif key == "RW":
                    _, number, lat, lon, elev_ft, freq, brg, crs, len_ft = line.split(";")
                    runways[current_icao].append(Runway(number, float(lat), float(lon), float(crs), float(elev_ft), float(freq) if freq != 0 else None))
                else:
                    continue
            return airports, dict(runways)

    @staticmethod
    def _load_airways(path: Path) -> dict[str, list[AirwayLeg]]:
        airways: dict[str, list[AirwayLeg]] = defaultdict(list)
        with path.open("r", encoding="utf-8") as f:
            for line in f:
            #V16 001 LAX 33.933150 -118.432014
            #V16 002 DODGR 33.929061 -118.138508
            #V16 003 LAHAB 33.925653 -117.925894
            #V16 004 PRADO 33.923169 -117.783806
            #V16 005 WISUP 33.921986 -117.718908
            #V16 006 PDZ 33.918336 -117.529997
                if not line:
                    continue

                name, sequence, fix, lat, lon = line.split(" ")
                airways[name].append(AirwayLeg(int(sequence)-1, fix, float(lat), float(lon)))

        return dict(airways)

    def sid_stars_path(self, icao: str) -> Path:
        return self.root / "SIDSTARS" / f"{icao}.txt"


def fpln_parse(navdata: Navdata, fpln: str):
    #MAIN
    waypoints: list[str] = fpln.split(" ")

    #airports
    dep_icao, dep_rwy = waypoints.pop(0).split("/") #departure airport icao code and runway
    arr_icao, arr_rwy = waypoints.pop(-1).split("/") #arrival airport icao code and runway
    dep_runways: list[Runway] = init_runways(navdata, dep_icao)
    arr_runways: list[Runway] = init_runways(navdata, arr_icao)
    dep_apt: Airport = init_airport(navdata, dep_icao, dep_runways, dep_rwy)
    arr_apt: Airport = init_airport(navdata, arr_icao, arr_runways, arr_rwy)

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
        sid_wpts = sid_star(navdata, dep_apt, sid)[:-1]
    if star:
        star_wpts = sid_star(navdata, arr_apt, star)[1:]
    

    enroute_waypoints: list[Waypoint] = parse_enroute(navdata, waypoints, dep_apt, init_crz_alt_ft, init_crz_tas_kts)
    sid_wpts.extend(enroute_waypoints)
    sid_wpts.extend(star_wpts)
    wpts: list[Waypoint] = sid_wpts #all waypoints

    route = Route(dep_apt, arr_apt, wpts, init_crz_alt_ft, init_crz_tas_kts, sid=sid, star=star)
    print(*wpts, sep='\n')

def convert_cruise(cruise: str) -> tuple[float, float]:
    """takes in an ICAO formatted string and returns the altitude in feet and true air speed in knots"""
    crz_alt_ft: float = float(cruise.split("F")[1])*100 #initial cruise altitude, ft
    if cruise[0] == "N": #if knots
        crz_tas_kts: float = float(cruise.split("F")[0][1:])
    elif cruise[0] == "K": #if kph
        crz_tas_kts: float = math.floor(float(cruise.split("F")[0][1:])/1.852)
    elif cruise[0] == "M": #if mach number (for ISA+0)
        crz_tas_kts: float = math.floor(float(cruise.split("F")[0][1:])*5.79)

    return crz_alt_ft, crz_tas_kts

def sid_star(navdata: Navdata, apt: Airport, procedure: str) -> list[Waypoint]:
    """takes in an airport object and the procedure's name and fetches that procedure in the NavData. returns a list with all of the waypoints within the procedure with all respective constraints"""
    target_apt_file: Path = navdata.sid_stars_path(apt.icao)
    with target_apt_file.open("r", encoding="utf-8") as f:
        search_str_sid = f"SID {procedure}"
        search_str_star = f"STAR {procedure}"
        procedure_str = ""
        flag = False
        
        #sid/star lookup
        lines = f.readlines()
        for line in lines:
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

        #SID LEDV3C RNW 29 TRK 291 UNTIL 1000 FIX WW293 
        #FIX WW230 AT OR ABOVE 4000 FIX WW266 FIX LEDVA

        #STAR NEMA2W.ALL FIX NEMAL AT OR ABOVE 9000 FIX NIMDU AT OR BELOW 33000 AT OR ABOVE 9000 
        #FIX LIMRA AT OR ABOVE 9000 FIX GAMLI AT OR ABOVE 9000 FIX BARUG AT OR BELOW 17000 AT OR ABOVE 9000 
        #FIX WW450 AT OR ABOVE 9000 FIX BALAD AT OR ABOVE 8000

        wpts: list[str] = procedure_str.split(" ")

        kind:str = wpts.pop(0) #sid/star
        name:str = wpts.pop(0) #actual designation e.g. LANU1F

        wpts: list[str] = procedure_str.split("FIX")[1:]
        proc: Procedure = Procedure(ProcedureType(kind), name, wpts)
        proc_wpts: list[Waypoint] = [parse_waypoint(navdata, p, apt) for p in proc.waypoints]

        for wpt in proc_wpts:
            wpt.procedure = proc

    return proc_wpts

def parse_waypoint(navdata: Navdata, waypoint: str, apt: Airport) -> Waypoint:
    """takes in a fix identifier and a reference airport object and fetches the coordinates of a waypoint checking for duplicates 
    and picking the closest name-match to the specified airport"""
    #[' OVERFLY WW267 SPEED 205 TURN LEFT DIRECT ', ' WW160 ', ' WW468 ', ' WW470 ', ' WW471 ', ' LANUX\n']
    waypoint = waypoint.replace("OVERFLY", '').strip().strip("\n")
    name: str = waypoint.split(" ")[0] #waypoint name
    alt_constraint: AltitudeConstraint = parse_alt_constraint(waypoint)
    spd_constraint: SpeedConstraint = parse_spd_constraint(waypoint)

    #duplicates may arise.. e.g. NEMAL
    #naive implementation of just subtracting the coordinates. subject to change
    #WW981                   WW981 47.950503  16.777628
    #79W07                   79W07-79.000000-107.000000
    candidates: list[tuple[float, float]] = navdata.fixes[name]

    if len(candidates) == 0:
        raise ValueError(f"FIX {name} not found!")

    if len(candidates) > 1:
        for idx, fix in enumerate(candidates):
            fix_lat = candidates[idx][0]
            fix_lon = candidates[idx][1]
            candidates[idx] = Waypoint(name, fix_lat, fix_lon, spd_constraint=spd_constraint, alt_constraint=alt_constraint)
        best = min(candidates, key=lambda wp: ((wp.lat - apt.lat) ** 2 + (((wp.lon - apt.lon + 180.0) % 360.0) - 180.0) ** 2))
    else:
        fix_lat = candidates[0][0]
        fix_lon = candidates[0][1]
        best = Waypoint(name, fix_lat, fix_lon, spd_constraint=spd_constraint, alt_constraint=alt_constraint)
    return best


    #   MISSING
    #transitions and approaches
    #!!!

def parse_airway(navdata: Navdata, airway: str, start_fix: str, end_fix: str) -> list[Waypoint]:
    """takes in an airway identifier as well as the entry and exit points and returns all of the fixes passed between the two specified fixes including the 'edges'"""
    airway_fixes: list[AirwayLeg] = navdata.airways[airway]
    waypoints: list = []
    start_wpt: AirwayLeg = next(leg for leg in airway_fixes if leg.fix_name == start_fix)
    end_wpt: AirwayLeg = next(leg for leg in airway_fixes if leg.fix_name == end_fix)

    step = 1 if start_wpt.sequence<end_wpt.sequence else -1
    if step == 1:
        end_wpt.sequence = end_wpt.sequence+1
    else:
        end_wpt.sequence = end_wpt.sequence-1

    for idx in range(start_wpt.sequence, end_wpt.sequence, step): #for every waypoint on the airway between start and end fixes
        #currently runs over every waypoint including the starting one - check for duplicates later
        wpt: AirwayLeg = airway_fixes[idx]

        waypoints.append(Waypoint(wpt.fix_name, wpt.lat, wpt.lon, airway=airway))

    return waypoints


def parse_enroute(navdata: Navdata, enroute_wpts: list[str], dep_apt: Airport, init_crz_alt_ft: float, init_crz_tas_kts: float) -> list[Waypoint]:
    """takes in a list of the identifiers of all enroute fixes, a reference airport, initial cruise altitude and 
    initial cruise speed and returns a list of waypoint objects with their respective altitudes attached. supports step climbs."""
    #['ADAMA', 'DCT', 'VEDER', 'L140', 'ALAMU/N0472F410', 'DCT', 'EPARI', 'DCT', 'PARAK', 'DCT', 'VAGEN', 'DCT', 'MAKED', 'UL617', 'KEA', 'UL607', 'GIVIS', 'T514', 'XAVIS']
    raw = [wpt for wpt in enroute_wpts if wpt != "DCT"]
    waypoints: list[Waypoint] = []
    for idx, wpt in enumerate(raw):
        name = wpt.split("/")[0]

        if any(char.isdigit() for char in name) and not wpt[0].isdigit(): #if is an airway (last check for oceanic waypoints e.g. 81N100W, as they always begin with a number)
            airway = parse_airway(navdata, wpt, raw[idx-1].split("/")[0], raw[idx+1].split("/")[0])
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
                waypoints.append(parse_waypoint(navdata, name, dep_apt))
    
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
    #'NIMDU AT OR BELOW 33000 AT OR ABOVE 9000'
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
    #'WW676 AT OR ABOVE 5000 SPEED 230'
    """takes in a raw string with a fix as well as its constraints and returns a respective object or None if no constraint exists"""
    if "SPEED" in waypoint:
        speed_constraint_kts = float(waypoint.split("SPEED")[1].lstrip().split(" ")[0]) #extracts the speed constraint
        return SpeedConstraint(ConstraintType.AT, speed_constraint_kts, speed_constraint_kts)
    return None


def init_runways(navdata: Navdata, icao: str) -> list[Runway]:
    """takes in an ICAO code and returns an list of runway objects with their respective attributes
    (number, length, bearing, latitude, longitude, localizer frequency, course and threshold elevation)"""
    return navdata.runways[icao]

def init_airport(navdata: Navdata, icao: str, runways: list[Runway], runway_in_use: str = None) -> Airport:
    """takes in an ICAO code and optionally a runway and returns an object combining everything with the coordinates"""
    lat, lon, elev_ft = navdata.airports[icao]
    return Airport(icao, lat, lon, runways, elev_ft, runway_in_use=runway_in_use)


if __name__ == "__main__":
    navdata: Navdata = Navdata.from_dir(navdata_path)

    EXAMPLE = "LOWW/34 N0447F230 ADAM1D ADAMA DCT VEDER L140 ALAMU/N0472F410 DCT EPARI DCT PARAK DCT VAGEN DCT MAKED UL617 KEA UL607 GIVIS T514 XAVIS XAVI1A LGIR/27"
    EXAMPLE2 = "OMDB/12R N0483F320 DAVM4G DAVMO M318 GABKO M317 RADEB N440 EMINI Z748 SRJ W32 ROVAD/N0475F340 Y4 DHN R794 NSH N39 ULDUS P574 AKUKU/N0467F360 P574 NOGBU/N0468F350 N60 KOLIB/N0466F360 N60 LOKOZ M158 LEDGI M161 MOF T793 ALOPU T173 SONIB T533 GIMON T532 NIRUT DCT 78N030E/N464F380 82N000E/M082F390 DCT PELRI/N0470F380 DCT 84N080W 81N100W 75N110W/N0465F400 70N115W/N0470F390 65N117W/N0473F410 60N118W DCT YQU DCT YDC DCT LMT J65 RBL DCT MRRLO DCT KSFO/10R"
    EXAMPLE3 = "EDDF/07R N488F320 MARU6E MARUN NEMAL NEMA2W LOWW/34"
    EXAMPLE4 = "UUEE/06R K0868F400 LIDR3F LIDRI T781 REPNU N858 BENIM L29 LAFAT DCT VABER DCT KORUP DCT KOMIB DCT LOHRE DCT BETEX DCT IDOSA UN857 TOLVU/N0463F390 DCT RAPOR DCT VEDUS VEDU9J LFPG/26L"

    fpln_parse(navdata, EXAMPLE2)