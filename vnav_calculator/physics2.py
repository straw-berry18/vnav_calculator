from dataclasses import dataclass, field

@dataclass
class State:
    pos: float #position along the route | nm
    alt: float #current altitude | ft
