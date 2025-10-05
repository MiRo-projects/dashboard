# models/callback_slow.py
"""
Slow update callbacks for MiRo dashboard (circadian / time-based displays).
Refactored to register_callbacks(app) pattern for self-contained main script.
"""

# Plotly Dash modules
from dash.dependencies import Input, Output
import plotly.graph_objs as go

# MiRo interface modules
from models.basic_functions import miro_ros_interface as mri

# --------------------------
# Callback registration
# --------------------------
def register_callbacks(app):
    """Register all slow interval callbacks on the provided app instance."""

    # Initialise MiRo clients
    miro_core = mri.MiRoCore()

    @app.callback(
        Output('circadian-graph', 'figure'),
        [Input('interval-slow', 'n_intervals')]
    )
    def callback_slow(_):
        # Circadian graph
        time_raw = miro_core.time_raw if miro_core.time is not None else 0

        # Convert fractional day to degrees for polar clock
        circ_hrs = (time_raw * 720) - 30
        _, raw_min = divmod(time_raw * 24, 1)
        circ_min = (raw_min * 360) - 30

        hand_width = 40
        hr_hand_length = 0.6
        min_hand_length = 0.9

        # Minute hand
        minute_hand = go.Scatterpolar(
            fill='toself',
            fillcolor='lightsteelblue',
            hoverinfo='none',
            line={'color': 'black', 'width': 0.5},
            mode='lines',
            r=[0, 0.1, min_hand_length, 0.1, 0],
            theta=[0, circ_min - hand_width, circ_min, circ_min + hand_width, 0]
        )

        # Hour hand
        hour_hand = go.Scatterpolar(
            fill='toself',
            fillcolor='steelblue',
            hoverinfo='none',
            line={'color': 'black', 'width': 0.5},
            mode='lines',
            r=[0, 0.1, hr_hand_length, 0.1, 0],
            theta=[0, circ_hrs - hand_width, circ_hrs, circ_hrs + hand_width, 0]
        )

        circ_layout = go.Layout(
            margin={'b': 20, 'l': 20, 'r': 20, 't': 20},
            polar={
                'angularaxis': {
                    'direction': 'clockwise',
                    'rotation' : 60,
                    'showgrid' : False,
                    'thetaunit': 'degrees',
                    'tickmode' : 'array',
                    'ticktext' : [str(hr) for hr in range(1, 13)],
                    'tickvals' : [d for d in range(0, 360, 30)],
                    'type'     : 'linear'
                },
                'radialaxis': {'range': [0, 1], 'visible': False}
            },
            showlegend=False
        )

        return {
            'data': [minute_hand, hour_hand],
            'layout': circ_layout
        }
