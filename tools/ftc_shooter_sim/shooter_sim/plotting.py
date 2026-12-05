"""Plotly figures (kept out of app.py so they can be reused/tested)."""

from __future__ import annotations

import math

import numpy as np
import plotly.graph_objects as go

from .simulation import ABOVE, HMISS, PASS, SHORT, ShotResult

OUTCOME_COLORS = {PASS: "#1a9850", SHORT: "#d73027", ABOVE: "#fc8d59", HMISS: "#7b3294"}


def trajectory_figure(res: ShotResult, launch_x: float, launch_y: float,
                      ball_radius: float, target_depth: float) -> go.Figure:
    g = res.geometry
    color = OUTCOME_COLORS.get(res.outcome, "#555555")
    fig = go.Figure()
    k = res.event_index

    # Trajectory: solid up to the event (score / impact), dotted afterwards
    # (the dotted part ignores the collision - shown only for intuition).
    fig.add_trace(go.Scatter(x=res.x[:k + 1], y=res.y[:k + 1], mode="lines",
                             line=dict(color=color, width=3), name="Trajectory (ball centre)"))
    if k < len(res.x) - 1:
        fig.add_trace(go.Scatter(x=res.x[k:], y=res.y[k:], mode="lines",
                                 line=dict(color=color, width=1, dash="dot"),
                                 name="Path if unobstructed"))

    # Target edges (solid) and opening (green).
    for s in g.segments:
        fig.add_trace(go.Scatter(x=[s.x1, s.x2], y=[s.y1, s.y2], mode="lines",
                                 line=dict(color="#333333", width=6), name=s.name,
                                 showlegend=False, hovertext=s.name, hoverinfo="text"))
    if g.mode == "top":
        fig.add_trace(go.Scatter(x=[g.x_near, g.x_far], y=[g.y_low, g.y_low], mode="lines",
                                 line=dict(color="#1a9850", width=4, dash="dash"),
                                 name="HIVE opening (top-facing)"))
        if target_depth > 0:
            y_b = g.y_low - target_depth
            fig.add_trace(go.Scatter(x=[g.x_near, g.x_near, g.x_far, g.x_far],
                                     y=[g.y_low, y_b, y_b, g.y_low], mode="lines",
                                     line=dict(color="#999999", width=1, dash="dot"),
                                     name="CELL depth", hoverinfo="skip"))
    else:
        fig.add_trace(go.Scatter(x=[g.x_near, g.x_near], y=[g.y_low, g.y_high], mode="lines",
                                 line=dict(color="#1a9850", width=4, dash="dash"),
                                 name="HIVE opening (vertical)"))
        if target_depth > 0:
            fig.add_trace(go.Scatter(x=[g.x_near, g.x_near + target_depth, g.x_near + target_depth, g.x_near],
                                     y=[g.y_low, g.y_low, g.y_high, g.y_high], mode="lines",
                                     line=dict(color="#999999", width=1, dash="dot"),
                                     name="Opening depth", hoverinfo="skip"))

    # Ball drawn at true size at the event point.
    fig.add_shape(type="circle", x0=res.event_x - ball_radius, x1=res.event_x + ball_radius,
                  y0=res.event_y - ball_radius, y1=res.event_y + ball_radius,
                  line=dict(color=color, width=2), fillcolor=color, opacity=0.35)
    fig.add_trace(go.Scatter(x=[res.event_x], y=[res.event_y], mode="markers",
                             marker=dict(color=color, size=9, symbol="x"),
                             name="Entry point" if res.plane_outcome == PASS else "Impact / end point"))

    # Shooter + launch angle indicator.
    L = 10.0
    th = math.radians(res.angle_deg)
    fig.add_trace(go.Scatter(x=[launch_x], y=[launch_y], mode="markers",
                             marker=dict(size=12, color="#2166ac", symbol="square"),
                             name=f"Shooter exit (h = {launch_y:.1f} in)"))
    fig.add_trace(go.Scatter(x=[launch_x, launch_x + L * math.cos(th)],
                             y=[launch_y, launch_y + L * math.sin(th)], mode="lines",
                             line=dict(color="#2166ac", width=3), name=f"Launch angle {res.angle_deg:.1f} deg"))
    fig.add_trace(go.Scatter(x=[launch_x, launch_x], y=[0, launch_y], mode="lines",
                             line=dict(color="#2166ac", width=1, dash="dot"), showlegend=False,
                             hoverinfo="skip"))

    # Apex.
    ia = int(np.argmax(res.y))
    fig.add_trace(go.Scatter(x=[res.x[ia]], y=[res.y[ia]], mode="markers",
                             marker=dict(size=7, color="#666666", symbol="triangle-up"),
                             name=f"Apex {res.y[ia]:.1f} in"))

    # Floor and distance dimension.
    x_max = max(float(np.max(res.x)), g.x_far) + 6
    fig.add_trace(go.Scatter(x=[min(0, launch_x) - 6, x_max], y=[0, 0], mode="lines",
                             line=dict(color="#8c6d31", width=3), name="Floor", hoverinfo="skip"))
    fig.add_annotation(x=0.5 * g.x_near, y=-4, text=f"distance = {g.x_near:.1f} in",
                       showarrow=False, font=dict(size=12))
    fig.add_trace(go.Scatter(x=[0, g.x_near], y=[-2, -2], mode="lines+markers",
                             line=dict(color="#444", width=1), marker=dict(symbol="line-ns", size=10),
                             showlegend=False, hoverinfo="skip"))

    y_top = max(float(np.max(res.y)), g.y_high + 10, launch_y + 10)
    fig.update_layout(
        height=560, margin=dict(l=10, r=10, t=40, b=10),
        title=f"{res.label} - {res.flywheel_rpm:.0f} RPM, {res.angle_deg:.1f} deg",
        xaxis=dict(title="Horizontal distance from robot reference (in)", range=[min(0, launch_x) - 6, x_max]),
        yaxis=dict(title="Height above floor (in)", range=[-8, y_top + 5], scaleanchor="x", scaleratio=1),
        legend=dict(orientation="h", yanchor="bottom", y=-0.35),
    )
    return fig


def success_map_figure(rpms, angles, success, clearance, title: str) -> go.Figure:
    z = np.where(success, np.nan_to_num(clearance, nan=0.0), np.nan)
    fig = go.Figure(go.Heatmap(x=rpms, y=angles, z=z, colorscale="Viridis",
                               colorbar=dict(title="Clearance (in)"),
                               hovertemplate="RPM %{x}<br>Angle %{y} deg<br>Clearance %{z:.2f} in<extra></extra>"))
    fig.update_layout(title=title, xaxis_title="Flywheel RPM", yaxis_title="Launch angle (deg)",
                      height=450, margin=dict(l=10, r=10, t=40, b=10))
    return fig


def fixed_angle_curve_figure(res) -> go.Figure:
    """RPM vs distance: pass band (shaded), table targets, fitted curve."""
    fig = go.Figure()
    dn = res.dense
    if len(dn):
        fig.add_trace(go.Scatter(x=dn["Distance (in)"], y=dn["Band High"], mode="lines",
                                 line=dict(width=0), showlegend=False, hoverinfo="skip"))
        fig.add_trace(go.Scatter(x=dn["Distance (in)"], y=dn["Band Low"], mode="lines",
                                 line=dict(width=0), fill="tonexty", fillcolor="rgba(26,152,80,0.2)",
                                 name="RPM pass band (angle nominal)"))
        fig.add_trace(go.Scatter(x=dn["Distance (in)"], y=dn["Fitted RPM"], mode="lines",
                                 line=dict(color="#2166ac", width=3), name="Fitted curve (robot)"))
        bad = dn[~dn["Scores"]]
        if len(bad):
            fig.add_trace(go.Scatter(x=bad["Distance (in)"], y=bad["Fitted RPM"], mode="markers",
                                     marker=dict(color="#d73027", size=9, symbol="x"),
                                     name="Fitted curve MISSES"))
    t = res.table.dropna(subset=["Target RPM"])
    fig.add_trace(go.Scatter(x=t["Distance (in)"], y=t["Target RPM"], mode="markers",
                             marker=dict(color="#333", size=8), name="Table target RPM"))
    fig.update_layout(title=f"Fixed hood {res.angle_deg:g} deg: flywheel RPM vs distance",
                      xaxis_title="Distance (in)", yaxis_title="Flywheel RPM", height=430,
                      margin=dict(l=10, r=10, t=40, b=10))
    return fig
