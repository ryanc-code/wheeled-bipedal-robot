"""
Batch cart-pole simulation tool - no live animation.

Set physical parameters, PID gains, a simulation duration, and an optional
scheduled shove (time + magnitude). Click "Run simulation" to run the full
duration in one shot and plot theta(t), x_c(t), and torque F(t).

This replaces the earlier live/real-time version, which fought matplotlib's
animation+widget interaction (blitting conflicts, resize event bugs, catch-up
feedback loops) for no real benefit here, since the graphs are what matter.
"""

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.widgets import TextBox, Button, RadioButtons

from initial_balancing.simulation import CartPoleSim, SimParams, CartPoleState, open_loop_controller

# --- simulation setup (reused across runs; reset() + fresh values each click) ---
params = SimParams(m=0.5, l=0.15, I_com=0.017, m_w=0.3, r=0.035)
params.I_w = 0.5 * params.m_w * params.r ** 2

sim = CartPoleSim(params=params, initial_state=CartPoleState(theta=0.08), dt=0.002)

# --- figure layout: graphs on the left, controls on the right ---
fig = plt.figure(figsize=(13, 9))

ax_theta = fig.add_axes([0.08, 0.70, 0.55, 0.26])
ax_xc = fig.add_axes([0.08, 0.39, 0.55, 0.26])
ax_F = fig.add_axes([0.08, 0.08, 0.55, 0.26])

ax_theta.set_ylabel("theta (rad)")
ax_xc.set_ylabel("x_c (m)")
ax_F.set_ylabel("F / tau (N*m)")
ax_F.set_xlabel("t (s)")
for ax in (ax_theta, ax_xc, ax_F):
    ax.grid(alpha=0.3)

theta_line, = ax_theta.plot([], [], color="steelblue")
xc_line, = ax_xc.plot([], [], color="darkorange")
F_line, = ax_F.plot([], [], color="seagreen")

shove_marker_theta = ax_theta.axvline(-1, color="red", linestyle="--", alpha=0.5)
shove_marker_xc = ax_xc.axvline(-1, color="red", linestyle="--", alpha=0.5)
shove_marker_F = ax_F.axvline(-1, color="red", linestyle="--", alpha=0.5)

# ============ typed numeric entry ============
values = {}


def make_textbox(rect, label, key, initial):
    values[key] = initial
    ax = fig.add_axes(rect)
    tb = TextBox(ax, label, initial=str(initial))

    def on_submit(text):
        try:
            values[key] = float(text)
        except ValueError:
            tb.set_val(str(values[key]))

    tb.on_submit(on_submit)
    return tb


# --- right-side control panel: simple vertical stacker ---
cursor = {"y": 0.94}


def stacked_textbox(label, key, initial, height=0.032, gap=0.008):
    y = cursor["y"]
    cursor["y"] -= (height + gap)
    return make_textbox([0.72, y, 0.22, height], label, key, initial)


stacked_textbox("m (chassis mass, kg)", "m", 0.5)
stacked_textbox("l (pivot-to-COM, m)", "l", 0.087)
stacked_textbox("I_com (kg*m^2)", "I_com", 0.017)
stacked_textbox("m_w (wheel mass, kg)", "m_w", 0.2)
stacked_textbox("r (wheel radius, m)", "r", 0.0335)

cursor["y"] -= 0.02  # small gap between sections
stacked_textbox("Kpp", "Kpp", -0.045)
stacked_textbox("Kip", "Kip", 0.0)
stacked_textbox("Kdp", "Kdp", -0.055)
stacked_textbox("Kpa", "Kpa", 0.8)
stacked_textbox("Kia", "Kia", 0.0)
stacked_textbox("Kda", "Kda", 0.1254)

cursor["y"] -= 0.02
stacked_textbox("Duration (s)", "duration", 5.0)
stacked_textbox("Shove time (s)", "shove_time", 2.0)
stacked_textbox("Shove magnitude (rad/s)", "shove_mag", 1.5)

cursor["y"] -= 0.02
ax_mode = fig.add_axes([0.72, cursor["y"] - 0.06, 0.22, 0.07])
mode_radio = RadioButtons(ax_mode, ["Open-loop", "PID (angle)"])
controller_mode = {"mode": "Open-loop"}


def on_mode_change(label):
    controller_mode["mode"] = label


mode_radio.on_clicked(on_mode_change)
cursor["y"] -= 0.10

ax_run = fig.add_axes([0.72, cursor["y"] - 0.05, 0.22, 0.05])
run_button = Button(ax_run, "Run simulation")

pid_state = {"integral_pos": 0.0, "prev_error_pos": 0.0, "integral_angle": 0.0, "prev_error_angle": 0.0, "filtered_dp": 0.0 }


def pid_controller(state, t):
    Kpp = values["Kpp"]
    Kip = values["Kip"]
    Kdp = values["Kdp"]
    Kpa = values["Kpa"]
    Kia = values["Kia"]
    Kda = values["Kda"]

    # outerloop, lean angle
    target_x = 0.0
    alpha = 0.2
    errorP = target_x - state.x_c
    pid_state["integral_pos"] += errorP * sim.dt
    Pp = Kpp * errorP
    Ip = Kip * pid_state["integral_pos"]
    # alpha = 0.1
    raw_derivative_p = (errorP - pid_state["prev_error_pos"]) / sim.dt
    pid_state["filtered_dp"] = alpha * raw_derivative_p + (1 - alpha) * pid_state.get("filtered_dp", 0)
    Dp = Kdp * pid_state["filtered_dp"]
    pid_state["prev_error_pos"] = errorP

    target_theta = Pp + Ip + Dp
    MAX_LEAN = 0.15
    if (abs(target_theta) > MAX_LEAN):
        print("max lean hit")
    target_theta = max(-MAX_LEAN, min(MAX_LEAN, target_theta))

    errorA = target_theta - state.theta
    pid_state["integral_angle"] += errorA * sim.dt
    Pa = Kpa * errorA
    Ia = Kia * pid_state["integral_angle"]
    Da = Kda * (errorA - pid_state["prev_error_angle"]) / sim.dt
    pid_state["prev_error_angle"] = errorA

    target_torque = Pa + Ia + Da
    MAX_TORQUE = 0.10/2  # N*m - pick based on your real motor's actual sustained capability
    target_torque = max(-MAX_TORQUE, min(MAX_TORQUE, target_torque))
    return target_torque


def run_simulation_and_plot(event):
    p = sim.params
    p.m = 0.297
    p.l = 0.1214
    p.I_com = 0.00077
    p.m_w = 0.07 * 2
    p.r = 0.0335
    p.I_w = 0.000035 * 2.0

    sim.reset()
    pid_state["integral_pos"] = 0.0
    pid_state["prev_error_pos"] = 0.0
    pid_state["integral_angle"] = 0.0
    pid_state["prev_error_angle"] = 0.0
    pid_state["filtered_dp"] = 0.0

    duration = values["duration"]
    shove_time = values["shove_time"]
    shove_mag = values["shove_mag"]
    steps = int(duration / sim.dt)
    shove_done = [False]

    hist_t, hist_theta, hist_xc, hist_F = [], [], [], []

    for _ in range(steps):
        if not shove_done[0] and sim.t >= shove_time:
            sim.state.theta_dot += shove_mag
            shove_done[0] = True

        if controller_mode["mode"] == "PID (angle)":
            F = pid_controller(sim.state, sim.t)
        else:
            F = open_loop_controller(sim.state, sim.t)
        sim_torque = F * 2
        hist_t.append(sim.t)
        hist_theta.append(sim.state.theta)
        hist_xc.append(sim.state.x_c)
        hist_F.append(sim_torque)

        sim.step(sim_torque, substeps=4)

        if not np.isfinite(sim.state.as_array()).all():
            print(f"Simulation diverged at t={sim.t:.3f}s - stopping early.")
            break

    theta_line.set_data(hist_t, hist_theta)
    xc_line.set_data(hist_t, hist_xc)
    F_line.set_data(hist_t, hist_F)

    for marker in (shove_marker_theta, shove_marker_xc, shove_marker_F):
        marker.set_xdata([shove_time, shove_time])

    for ax in (ax_theta, ax_xc, ax_F):
        ax.relim()
        ax.autoscale_view()

    fig.canvas.draw_idle()


run_button.on_clicked(run_simulation_and_plot)

plt.show()