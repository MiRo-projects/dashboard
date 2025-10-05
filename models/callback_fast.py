# models/callback_fast.py

# Plotly Dash modules
from dash.dependencies import Input, Output, State
import plotly.graph_objs as go

# MiRo dashboard modules
import dashboard_constants as con
from views.faces import affect_faces, sleep_faces
from views.layouts import dashboard_layouts

# MiRo interface modules
from models.basic_functions import miro_ros_interface as mri

# Other modules
import numpy as np

# Initialise MiRo clients
miro_core = mri.MiRoCore()

# --------------------------
# Callback registration
# --------------------------
def register_callbacks(app):
    """Register all fast interval callbacks on the provided app instance."""

    @app.callback(
        [
            # FIXME: Alerts not implemented yet
            # Output('ball-alert', 'is_open'),
            # Output('ball-alert-large', 'is_open'),
            # Output('face-alert', 'is_open'),
            # Output('face-alert-large', 'is_open'),
            Output('action-graph', 'figure'),
            Output('action-graph-large', 'figure'),
            Output('affect-graph', 'figure'),
            Output('affect-graph-large', 'figure'),
            Output('sleep-graph-large', 'figure'),
            Output('motivation-graph', 'figure'),
            Output('motivation-graph-large', 'figure'),
            Output('motivation_memory', 'data')
        ],
        [Input('interval-fast', 'n_intervals')],
        [State('motivation_memory', 'data')]
    )
    def callback_fast(_, data):
        # Initialise output dictionary
        output = {}

        # --------------------------
        # Action selection
        # --------------------------
        if (miro_core.selection_priority is not None) and (miro_core.selection_inhibition is not None):
            action_inhibition = np.array(miro_core.selection_inhibition.data)
            # Priority is negative to appear left of bar chart
            action_priority = np.array([-x for x in miro_core.selection_priority.data])
        else:
            action_inhibition = [0]
            action_priority = [0]

        action_data = [
            go.Bar(
                hoverinfo='text+y',
                marker={'color': '#F39C12'},
                name='Input',
                orientation='h',
                x=action_priority,
                y=dashboard_layouts['action_list']
            ),
            go.Bar(
                hoverinfo='none',
                marker={'color': '#95a5a6'},
                name='Output',
                orientation='h',
                x=action_inhibition,
                y=dashboard_layouts['action_list']
            )
        ]

        output['action-graph'] = {'data': action_data, 'layout': dashboard_layouts['action_layout']}
        output['action-graph-large'] = {'data': action_data, 'layout': dashboard_layouts['action_layout']}

        # --------------------------
        # Affect / mood / sleep
        # --------------------------
        if miro_core.emotion is not None:
            affect_data = {
                'emotion': go.Scatter(
                    x=np.array(np.round(miro_core.emotion.valence, 3)),
                    y=np.array(np.round(miro_core.emotion.arousal, 3)),
                    mode='markers',
                    name='Emotion',
                    marker={'color':'steelblue','size':15,'line':{'width':0.5,'color':'black'}},
                    opacity=0.7
                ),
                'mood': go.Scatter(
                    x=np.array(np.round(miro_core.mood.valence, 3)),
                    y=np.array(np.round(miro_core.mood.arousal, 3)),
                    mode='markers',
                    name='Mood',
                    marker={'color':'seagreen','size':15,'line':{'width':0.5,'color':'black'}},
                    opacity=0.7
                ),
                'sleep': go.Scatter(
                    x=np.array(np.round(miro_core.sleep.wakefulness, 3)),
                    y=np.array(np.round(miro_core.sleep.pressure, 3)),
                    mode='markers',
                    name='Wakefulness',
                    marker={'color':'salmon','size':15,'line':{'width':0.5,'color':'black'}},
                    opacity=0.7
                )
            }

            # Determine face based on mood
            for x in np.arange(0, 1, 0.2):
                for y in np.arange(0, 1, 0.3):
                    if (x < affect_data['mood'].x <= x + 0.2) and (y < affect_data['mood'].y <= y + 0.3):
                        affect_face = affect_faces['{0:.1f}'.format(x)]['{0:.1f}'.format(y)]

            # Determine sleep face
            for x in np.arange(0, 1, 0.25):
                if x < affect_data['sleep'].x <= x + 0.25:
                    sleep_face = sleep_faces['{0:.2f}'.format(x)]

            # Update layouts with faces
            dashboard_layouts['affect_layout']['images'] = [{
                'layer':'below','opacity':0.8,'sizing':'contain','sizex':0.3,'sizey':0.3,
                'source': affect_face,'x':0.5,'y':0.5,'xanchor':'center','yanchor':'middle'
            }]
            dashboard_layouts['sleep_layout']['images'] = [{
                'layer':'below','opacity':0.8,'sizing':'contain','sizex':0.3,'sizey':0.3,
                'source': sleep_face,'x':0.5,'y':0.5,'xanchor':'center','yanchor':'middle'
            }]

            output['affect-graph'] = {'data':[affect_data['emotion'], affect_data['mood'], affect_data['sleep']],
                                      'layout': dashboard_layouts['affect_layout']}
            output['affect-graph-large'] = {'data':[affect_data['emotion'], affect_data['mood']],
                                            'layout': dashboard_layouts['affect_layout']}
            output['sleep-graph-large'] = {'data':[affect_data['sleep']], 'layout': dashboard_layouts['sleep_layout']}
        else:
            # No data present
            output['affect-graph'] = {'layout': dashboard_layouts['affect_layout']}
            output['affect-graph-large'] = {'layout': dashboard_layouts['affect_layout']}
            output['sleep-graph-large'] = {'layout': dashboard_layouts['affect_layout']}

        # --------------------------
        # Motivation
        # --------------------------
        motivation_input = data
        if miro_core.motivation is not None:
            motivation_input['social'].append(miro_core.motivation.data[0])
            motivation_input['ball'].append(miro_core.motivation.data[1])

            # Trim to max length
            if len(motivation_input['social']) >= con.MOTIVATION_LENGTH:
                motivation_input['social'].pop(0)
                motivation_input['ball'].pop(0)

            motivation_data = {
                'social': go.Scatter(
                    x=np.arange(0, con.MOTIVATION_LENGTH, 1),
                    y=np.array(motivation_input['social']),
                    mode='lines',
                    name='Social',
                    marker={'color':'steelblue','size':15,'line':{'width':0.5}},
                    opacity=0.7,
                    hoverinfo='none'
                ),
                'ball': go.Scatter(
                    x=np.arange(0, con.MOTIVATION_LENGTH, 1),
                    y=np.array(motivation_input['ball']),
                    mode='lines',
                    name='Ball',
                    marker={'color':'mediumseagreen','size':15,'line':{'width':0.5}},
                    opacity=0.7,
                    hoverinfo='none'
                )
            }

            output['motivation-graph'] = {'data':[motivation_data['social'], motivation_data['ball']],
                                          'layout': dashboard_layouts['motivation_layout']}
            output['motivation-graph-large'] = {'data':[motivation_data['social'], motivation_data['ball']],
                                                'layout': dashboard_layouts['motivation_layout']}
        else:
            output['motivation-graph'] = {'layout': dashboard_layouts['motivation_layout']}
            output['motivation-graph-large'] = {'layout': dashboard_layouts['motivation_layout']}

        # --------------------------
        # Return outputs
        # --------------------------
        return (
            output['action-graph'],
            output['action-graph-large'],
            output['affect-graph'],
            output['affect-graph-large'],
            output['sleep-graph-large'],
            output['motivation-graph'],
            output['motivation-graph-large'],
            motivation_input
        )
