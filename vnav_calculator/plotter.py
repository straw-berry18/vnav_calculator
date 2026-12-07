import plotly.graph_objects as go
from plotly.subplots import make_subplots
from fpln_tools import Waypoint
from utils import *
import operator

"""
filename: str = "WZZ7862 LOWW-UDYZ (08-Feb-2026) #1.txt"
route: list[Waypoint] = fpln_initialize(filename) #array of waypoints
waypoint_names: list[str] = [x.name for x in route]
"""

def get_wind_master(gs_values: list[float], tas_values: list[float]) -> list[float]:
    return list(map(operator.sub, gs_values, tas_values))


#plotting
def vis_vnav_profile(filename: str, route: list[Waypoint], profile_dists: list[float], profile_alts: list[float], waypoint_distances: list[float], 
                     waypoint_altitudes: list[float], gs_values: list[float], wind_speed: list[float], tas_values: list[float]) -> None:
    waypoint_names: list[str] = [x.name for x in route]
    fig = make_subplots(specs=[[{"secondary_y": True}]])
    """
    #should be commented out
    fig.add_trace(go.Scatter( #vnav path 
        x=distances,
        y=altitudes,
        mode='lines+markers',
        name=f"{filename.split(' ')[0]}",
        line=dict(color='#00ffcc', width=3),
        marker=dict(size=6, color='white'),
        text=waypoint_names,

        hovertemplate=(
            '<b>%{text}</b><br>' +
            'Distance: %{x:.1f} NM<br>' +
            'Altitude: %{y:,.0f} ft' +
            '<extra></extra>' 
        )
        ))
    """
    
    """
    fig.add_trace(go.Scatter( #ground layer
        x=[0, max(distances)],
        y=[0, 0],
        mode='lines',
        name='Sea Level',
        line=dict(color='green', width=2),
        fill='tozeroy',
        fillcolor='rgba(0, 255, 0, 0.1)'
        ))
    """
    #add the actual descent curve
    #reversed_wp_names = [wp.name for wp in reversed(route)]

    #add the continuous line
    fig.add_trace(go.Scatter(
        x=profile_dists, 
        y=profile_alts,
        mode='lines',
        name='Calculated VNAV Path',
        line=dict(color='magenta', width=3, dash='solid'),
        hoverinfo='skip', #disable hover for the line
        legendgroup='vnav_layer' #tie this trace to the "vnav_layer" group
    ))

    #add the waypoint markers
    fig.add_trace(go.Scatter(
        x=waypoint_distances, 
        y=waypoint_altitudes,
        text=waypoint_names,
        mode='markers',
        marker=dict(size=8, color='white', line=dict(width=2, color='magenta')),
        hovertemplate='<b>%{text}</b><br>Dist: %{x:.1f} NM<br>Alt: %{y:,.0f} ft<extra></extra>',
        legendgroup='vnav_layer', #tie to the same group
        showlegend=False #hide from legend so we don't get duplicates
    ))

    #ground speed
    fig.add_trace(go.Scatter(
        x=profile_dists, 
        y=gs_values,
        mode='lines',
        name='Ground Speed (GS)',
        line=dict(color='yellow', width=2, dash='dot'), # Gold dotted line looks great for speed
        hovertemplate='<b>Speed</b><br>Dist: %{x:.1f} NM<br>GS: %{y:,.0f} kts<extra></extra>'
    ), secondary_y=True)

        #tas
    fig.add_trace(go.Scatter(
        x=profile_dists, 
        y=tas_values,
        mode='lines',
        name='TAS',
        line=dict(color='orange', width=2, dash='dot'),
        hovertemplate='<b>Speed</b><br>Dist: %{x:.1f} NM<br>GS: %{y:,.0f} kts<extra></extra>'
    ), secondary_y=True)

    #wind
    fig.add_trace(go.Scatter(
        x=profile_dists, 
        y=wind_speed,
        mode='lines',
        name='Wind Absolute',
        line=dict(color='cyan', width=2, dash='dashdot'),
        fill='tozeroy',  # Fills the area under the wind curve slightly
        fillcolor='rgba(0, 255, 255, 0.05)',
        hovertemplate='<b>Wind</b><br>Dist: %{x:.1f} NM<br>Speed: %{y:,.0f} kts<extra></extra>'
    ), secondary_y=True)

    #wind component
    wind_master = get_wind_master(gs_values, tas_values)

    fig.add_trace(go.Scatter(
        x=profile_dists, 
        y=wind_master,
        mode='lines',
        name='Wind Component',
        line=dict(color='darkblue', width=2, dash='dashdot'),
        fill='tozeroy',  # Fills the area under the wind curve slightly
        fillcolor='rgba(0, 255, 255, 0.05)',
        hovertemplate='<b>Wind</b><br>Dist: %{x:.1f} NM<br>Speed: %{y:,.0f} kts<extra></extra>'
    ), secondary_y=True)

    fig.update_layout( #styling
        title="Vertical Navigation & Speed Profile",
        xaxis_title='Cumulative Distance (NM)',
        template='plotly_dark',
        hovermode='x unified', # This draws a vertical line connecting Alt and GS when you hover!
        showlegend=True,
    )

    fig.update_yaxes(
        title_text="Altitude (ft)", 
        range=[0, 45000], 
        secondary_y=False,
        gridcolor='rgba(255, 255, 255, 0.1)' # Faint gridlines
    )
    
    #secondary y-axis (Ground Speed)
    fig.update_yaxes(
        title_text="Ground Speed (kts)", 
        range=[-100, 600], # Lock the GS axis to a logical aviation range
        secondary_y=True,
        showgrid=False # Hide the secondary grid to prevent a messy criss-cross pattern
    )

    fig.show()

"""
dist, cumul_dist = calculate_distances(route)


if __name__ == "__main__":
    for i in range(len(dist)):
        print(route[i].name, round(dist[i], 2))
    print(sum(x for x in dist))
    print(cumul_dist)
    print(f"offset coords: {calc_coordinates_from_offset((47.00, 0.00), (48.00, 0.00), 50)}")


test_altitudes: list = [] #delete
for i in range(len(dist)):
    test_altitudes.append(35000-200*i)


print("Starting plotly...")
#vis_vnav_profile(cumul_dist, test_altitudes, waypoint_names, profile_dists, profile_alts)
"""