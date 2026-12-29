"""Explore one SixSim run with python -m sixsim.analysis.dashboard RUN_DIRECTORY."""

import argparse

import plotly.graph_objects as go
from dash import ALL, MATCH, Dash, Input, Output, State, ctx, dcc, html, no_update

from . import simulation_output as so


DARK_STYLE = """
<style>
body {
    color-scheme: dark;
    background: #1e1e1e;
    color: #d4d4d4;
    --Dash-Fill-Inverse-Strong: #3c3c3c;
    --Dash-Fill-Interactive-Strong: #569cd6;
    --Dash-Fill-Interactive-Weak: #264f78;
    --Dash-Fill-Primary-Hover: #454545;
    --Dash-Fill-Primary-Active: #264f78;
    --Dash-Text-Strong: #d4d4d4;
    --Dash-Text-Weak: #bbb;
    --Dash-Text-Primary: #9cdcfe;
    --Dash-Stroke-Strong: #555;
    --Dash-Stroke-Weak: #454545;
}
input[type=number], input[type=search], aside button, #x .Select-control,
#x .Select-menu-outer, #x .Select-input input {
    background: #3c3c3c;
    border: 1px solid #555;
    color: #d4d4d4;
}
input::placeholder, small { color: #bbb; }
input:focus-visible, button:focus-visible { outline: 1px solid #569cd6; }
#x .Select-value-label { color: #d4d4d4 !important; }
#x .VirtualizedSelectFocusedOption, aside button:hover { background: #264f78 !important; }
</style>
"""


def plot_data(truth):
    data = truth.copy()
    data["altitude_m"] = so.altitude_m(truth)
    data["roll_rad"], data["pitch_rad"], data["yaw_rad"] = so.euler_angles_rad(truth)
    if "position_ned_derivative_mps.x" in truth:
        data["flight_path_angle_rad"] = so.flight_path_angle_rad(truth)
    if "air_relative_velocity_body_mps.x" in truth:
        data["aoa_total_rad"] = so.aoa_total_rad(truth)
        data["aoa_roll_rad"] = so.aoa_roll_rad(truth)
    if "aerodynamics.force_body_n.x" in truth:
        data["lift_n"], data["drag_n"], data["side_force_n"] = so.wind_axis_forces_n(truth)
    return data


def reference_variables(data, area, length, lateral):
    values = {}
    if length and length > 0 and "temperature_k" in data:
        values["Reynolds"] = so.reynolds_number(data, length)
    if not area or area <= 0 or "lift_n" not in data:
        return values

    wind = so.wind_axis_coefficients(data, area)
    values.update(CL=wind.CL, CD=wind.CD, CY_wind=wind.CY)
    # Undefined lengths leave their moment coefficients unavailable.
    body = so.body_axis_coefficients(data, area, length or float("nan"), lateral or float("nan"))
    values.update(CA=body.CA, CY=body.CY, CN=body.CN)
    if length and length > 0:
        values["Cm"] = body.Cm
    if lateral and lateral > 0:
        values.update(Cl=body.Cl, Cn=body.Cn)
    return values


def category(name):
    if "derivative" in name:
        return "State derivatives"
    if "force_body" in name or "moment_body" in name:
        return "Forces and moments"
    if name.startswith(("position_", "velocity_", "omega_", "q_body", "time_")):
        return "Rigid body"
    if "mass" in name or "inertia" in name:
        return "Mass properties"
    return "Flight conditions"


def create_app(output):
    data = plot_data(output.truth)
    coefficients = ["CA", "CY", "CN", "Cl", "Cm", "Cn", "CL", "CD", "CY_wind"]
    groups = {"Aerodynamic coefficients": coefficients, "Derived": ["Reynolds"], "Flight conditions": []}
    for name in data:
        group = category(name) if name in output.truth else "Derived"
        groups.setdefault(group, []).append(name)
    names = [name for group in groups.values() for name in group]
    # Space successive hues by the golden angle, independent of active selections.
    colors = {name: f"hsl({round(i * 137.508) % 360}, 80%, 72%)" for i, name in enumerate(names)}

    active = []
    sections = []
    for group, columns in groups.items():
        rows = []
        for name in columns:
            selector = dcc.RadioItems(
                id={"type": "axis", "name": name},
                options=["L", "R"],
                value="L" if name == "altitude_m" else None,
                inline=True,
                style={"whiteSpace": "nowrap", "accentColor": "#569cd6"},
            )
            remove = html.Button("×", id={"type": "remove", "name": name},
                                 title=f"Remove {name}", style={"cursor": "pointer"})
            active.append(html.Div(html.Div(
                [html.Span(style={"backgroundColor": colors[name], "borderRadius": "50%",
                                  "width": 10, "height": 10, "flexShrink": 0}),
                 html.Span(name, style={"overflowWrap": "anywhere", "flex": 1}), selector, remove],
                style={"display": "flex", "alignItems": "center", "gap": 8,
                       "justifyContent": "space-between", "padding": "7px 0"},
            ), id={"type": "active", "name": name}, hidden=name != "altitude_m"))
            rows.append(html.Div(html.Button(
                f"+  {name}", id={"type": "add", "name": name},
                style={"width": "100%", "textAlign": "left", "padding": "6px 0",
                       "border": "none", "background": "transparent", "color": "inherit",
                       "font": "inherit", "cursor": "pointer", "overflowWrap": "anywhere"},
            ), id={"type": "row", "name": name}))
        sections.append(html.Details([
            html.Summary(group, style={"cursor": "pointer", "fontWeight": 600,
                                       "padding": "12px 0", "color": "#569cd6"}),
            *rows,
        ], open=True, id={"type": "group", "name": group}))

    app = Dash(__name__, title=f"SixSim · {output.directory.name}")
    app.index_string = app.index_string.replace("</head>", DARK_STYLE + "</head>")
    app.layout = html.Div([
        html.Aside([
            html.Details([
                html.Summary("Reference dimensions", style={"cursor": "pointer", "fontWeight": 600}),
                *[html.Label([label, dcc.Input(id=key, type="number", value=default, min=0, step="any",
                                               style={"width": "50%", "padding": 5})],
                             style={"display": "flex", "justifyContent": "space-between", "marginTop": 6})
                  for key, label, default in [("sref", "Sref (m²)", 0.0081886),
                                              ("lref", "Lref (m)", 0.102108),
                                              ("latref", "Latref (m)", 0.102108)]],
                html.Small("Defaults use Atlas sustainer dimensions."),
            ], open=True, hidden="temperature_k" not in data and "lift_n" not in data),
            html.H3("Active variables"),
            html.Small("L = left axis   ·   R = right axis"),
            html.Div(active, style={"overflowY": "auto", "maxHeight": "25vh"}),
            html.H3("Available variables"),
            dcc.Input(id="search", type="search", placeholder="Search variables",
                      style={"width": "100%", "padding": 9}),
            html.Div(sections, style={"overflowY": "auto", "flex": 1}),
        ], style={"width": "clamp(270px, 30vw, 410px)", "padding": 16,
                  "background": "#252526", "display": "flex", "flexDirection": "column"}),
        html.Main([
            html.H2(f"SixSim / {output.directory.name}"),
            html.Div([
                html.Div(["X-axis", dcc.Dropdown(list(data), "time_s", id="x", clearable=False)],
                         style={"flex": 1, "minWidth": 200}),
                *[html.Label([label, dcc.Input(id=key, type="number", step="any", placeholder=hint,
                                               style={"display": "block", "width": 105, "padding": 9})])
                  for key, label, hint in [("start", "Start (s)", "Run start"),
                                           ("end", "End (s)", "Run end")]],
            ], style={"display": "flex", "gap": 14, "flexWrap": "wrap"}),
            dcc.Graph(id="graph", responsive=True, config={"scrollZoom": True, "displaylogo": False},
                      style={"flex": 1, "minHeight": 320}),
        ], style={"flex": 1, "minWidth": 0, "padding": 16, "display": "flex", "flexDirection": "column"}),
    ], style={"display": "flex", "height": "calc(100vh - 16px)", "font": "14px system-ui",
              "color": "#d4d4d4"})

    dimensions = [Input(key, "value") for key in ("sref", "lref", "latref")]

    @app.callback(Output("x", "options"), Output("x", "value"), *dimensions, State("x", "value"))
    def update_options(area, length, lateral, x):
        options = list(data) + list(reference_variables(data.iloc[:0], area, length, lateral))
        return options, x if x in options else "time_s"

    @app.callback(
        Output({"type": "axis", "name": MATCH}, "value"),
        Input({"type": "add", "name": MATCH}, "n_clicks"),
        Input({"type": "remove", "name": MATCH}, "n_clicks"),
        prevent_initial_call=True,
    )
    def select_variable(add_clicks, remove_clicks):
        return "L" if ctx.triggered_id["type"] == "add" else None

    @app.callback(
        Output({"type": "active", "name": ALL}, "hidden"),
        Output({"type": "row", "name": ALL}, "hidden"),
        Output({"type": "group", "name": ALL}, "hidden"),
        Output({"type": "group", "name": ALL}, "open"),
        Input("search", "value"), Input("x", "options"),
        Input({"type": "axis", "name": ALL}, "value"),
    )
    def search(query, options, axes):
        query = (query or "").strip().lower()
        selected = {name for name, axis in zip(names, axes) if axis and name in options}
        visible = {name for name in options if name not in selected and query in name.lower()}
        hidden = [name not in visible for name in names]
        empty = [visible.isdisjoint(group) for group in groups.values()]
        opened = [True] * len(groups) if query and ctx.triggered_id == "search" else [no_update] * len(groups)
        return [name not in selected for name in names], hidden, empty, opened

    @app.callback(
        Output("graph", "figure"),
        Input("x", "value"), Input("start", "value"), Input("end", "value"),
        Input({"type": "axis", "name": ALL}, "value"), *dimensions,
    )
    def draw(x, start, end, axes, area, length, lateral):
        samples = data
        if start is not None:
            samples = samples[samples.time_s >= start]
        if end is not None:
            samples = samples[samples.time_s <= end]

        samples = samples.assign(**reference_variables(samples, area, length, lateral))
        if x not in samples:
            x = "time_s"
        axes = [axis if name in samples else None for name, axis in zip(names, axes)]
        fig = go.Figure()
        for name, axis in zip(names, axes):
            if not axis:
                continue
            fig.add_scattergl(
                x=samples[x], y=samples[name], name=f"{name} ({axis})",
                yaxis="y2" if axis == "R" and "L" in axes else "y",
                mode="lines" if x == "time_s" and len(samples) > 1 else "markers",
                line={"color": colors[name]}, marker={"size": 5, "color": colors[name]},
                customdata=samples.time_s,
                hovertemplate="x = %{x}<br>y = %{y}<br>t = %{customdata:.4f} s",
            )
        fig.update_layout(
            template="plotly_dark", xaxis_title=x, dragmode="zoom",
            paper_bgcolor="#1e1e1e", plot_bgcolor="#1e1e1e", font_color="#d4d4d4",
            hoverlabel=dict(bgcolor="#252526", bordercolor="#569cd6", font_color="#eee"),
            modebar=dict(bgcolor="#1e1e1e", color="#bbb", activecolor="#569cd6"),
            yaxis={"side": "left" if "L" in axes else "right"},
            yaxis2={"overlaying": "y", "side": "right", "showgrid": False},
            legend={"orientation": "h", "y": 1.12}, margin=dict(l=65, r=65, t=70, b=65),
        )
        fig.update_xaxes(gridcolor="#383838", zerolinecolor="#555")
        fig.update_yaxes(gridcolor="#383838", zerolinecolor="#555")
        if samples.empty or not fig.data:
            message = "No samples in this time window" if samples.empty else "Add a variable from the sidebar"
            fig.add_annotation(text=message, x=0.5, y=0.5, xref="paper", yref="paper", showarrow=False)
        return fig

    return app


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run_directory")
    args = parser.parse_args()
    create_app(so.load_simulation_output(args.run_directory)).run()
