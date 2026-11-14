from dataclasses import dataclass, field
import numpy as np
from initial_balancing.dynamics_derivation import theta_ddot_func, x_c_ddot_func


G = 9.80655


@dataclass
class SimParams:
    m: float = 0.5
    l: float = 0.5
    I_com: float = 0.001
    I_w: float = 0.0005
    m_w: float = 0.2
    r: float = 0.035


@dataclass
class CartPoleState:
    theta: float = 0.08
    theta_dot: float = 0
    x_c: float = 0.0
    x_c_dot: float = 0.0

    def as_array(self):
        return np.array([self.theta, self.theta_dot, self.x_c, self.x_c_dot])

    @staticmethod
    def from_array(arr):
        return CartPoleState(theta=arr[0], theta_dot=arr[1], x_c=arr[2], x_c_dot=arr[3])


class CartPoleSim:
    def __init__(self, params: SimParams = None, initial_state: CartPoleState = None, dt: float = 0.002):
        self.params = params or SimParams()
        self.dt = dt
        self._initial_state = initial_state or CartPoleState()
        self.state = CartPoleState(**self._initial_state.__dict__)
        self.t = 0.0

    def reset(self):
        self.state = CartPoleState(**self._initial_state.__dict__)
        self.t = 0.0
        return self.state

    def _derivatives(self, s: np.ndarray, F: float) -> np.ndarray:
        """F here is motor torque (tau), not a linear force - naming kept for
        backward compatibility with step()/run_simulation()."""
        theta, theta_dot, x_c, x_c_dot = s
        p = self.params

        th_ddot = theta_ddot_func(theta, theta_dot, F, p.m, p.l, G, p.I_com, p.I_w, p.m_w, p.r)
        xc_ddot = x_c_ddot_func(theta, theta_dot, F, p.m, p.l, G, p.I_com, p.I_w, p.m_w, p.r)

        return np.array([theta_dot, th_ddot, x_c_dot, xc_ddot])

    def step(self, F: float, substeps: int = 1) -> CartPoleState:
        """Advance the simulation by self.dt using RK4, applying constant torque F over the interval."""
        sub_dt = self.dt / substeps
        s = self.state.as_array()

        for _ in range(substeps):
            k1 = self._derivatives(s, F)
            k2 = self._derivatives(s + sub_dt / 2 * k1, F)
            k3 = self._derivatives(s + sub_dt / 2 * k2, F)
            k4 = self._derivatives(s + sub_dt * k3, F)
            s = s + sub_dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)

        self.state = CartPoleState.from_array(s)
        self.t += self.dt
        return self.state


def open_loop_controller(state: CartPoleState, t: float) -> float:
    """Placeholder: no control input at all. The pendulum will fall."""
    return 0.0


def closed_loop_controller(state: CartPoleState, t: float) -> float:
    F = -1 * state.theta
    return F


def run_simulation(controller=closed_loop_controller, duration: float = 5.0, dt: float = 0.002,
                    params: SimParams = None, initial_state: CartPoleState = None):
    """
    Runs the sim for `duration` seconds, calling controller(state, t) -> F
    every step. F is motor torque in N*m (not a linear force) under the
    wheeled-chassis model. Returns arrays of time, theta, theta_dot, x_c,
    x_c_dot, F for plotting/analysis.
    """
    sim = CartPoleSim(params=params, initial_state=initial_state, dt=dt)
    steps = int(duration / dt)

    log = {k: np.zeros(steps) for k in ["t", "theta", "theta_dot", "x_c", "x_c_dot", "F"]}

    for i in range(steps):
        F = controller(sim.state, sim.t)
        log["t"][i] = sim.t
        log["theta"][i] = sim.state.theta
        log["theta_dot"][i] = sim.state.theta_dot
        log["x_c"][i] = sim.state.x_c
        log["x_c_dot"][i] = sim.state.x_c_dot
        log["F"][i] = F
        sim.step(F)

    return log

def animate_cartpole(log, params: SimParams, fps: int = 50, save_path: str = None):
    """
    Plays back a logged trajectory (from run_simulation) as an animation
    of the wheel and pendulum. Pass save_path='out.mp4' or 'out.gif' to save
    instead of showing live (mp4 needs ffmpeg installed, gif needs pillow).
    """
    import matplotlib.pyplot as plt
    import matplotlib.animation as animation
    import matplotlib.patches as patches
 
    dt = log["t"][1] - log["t"][0]
    skip = max(1, int(round(1 / (fps * dt))))
    frame_idx = list(range(0, len(log["t"]), skip))
 
    l = params.l
    r = params.r
    x_range = max(1.0, float(np.max(np.abs(log["x_c"]))) + l + 0.3)
 
    fig, ax = plt.subplots(figsize=(7, 5))
    ax.set_xlim(-x_range, x_range)
    ax.set_ylim(-r - 0.1, l + 0.3)
    ax.set_aspect("equal")
    ax.axhline(-r, color="gray", linewidth=1)  # ground, tangent to wheel bottom
    ax.set_xlabel("x (m)")
    ax.set_title("Wheeled chassis simulation")
 
    wheel_patch = patches.Circle((0, 0), r, fc="steelblue", ec="black", zorder=3)
    ax.add_patch(wheel_patch)
    spoke_line, = ax.plot([], [], "-", color="white", linewidth=2, zorder=4)
    rod_line, = ax.plot([], [], "k-", linewidth=2, zorder=2)
    bob_dot, = ax.plot([], [], "o", color="darkorange", markersize=12, zorder=2)
    time_text = ax.text(0.02, 0.95, "", transform=ax.transAxes)
 
    def init():
        wheel_patch.center = (0, 0)
        spoke_line.set_data([], [])
        rod_line.set_data([], [])
        bob_dot.set_data([], [])
        time_text.set_text("")
        return wheel_patch, spoke_line, rod_line, bob_dot, time_text
 
    def update(i):
        xc = log["x_c"][i]
        theta = log["theta"][i]
 
        # wheel center (axle) sits at (xc, 0), same pivot the rod hangs from
        wheel_patch.center = (xc, 0)
 
        # rolling-without-slipping: phi = x_c / r
        phi = xc / r
        spoke_x = [xc, xc + r * np.cos(phi)]
        spoke_y = [0, r * np.sin(phi)]
        spoke_line.set_data(spoke_x, spoke_y)
 
        bob_x = xc - l * np.sin(theta)
        bob_y = l * np.cos(theta)
        rod_line.set_data([xc, bob_x], [0, bob_y])
        bob_dot.set_data([bob_x], [bob_y])
 
        time_text.set_text(f"t = {log['t'][i]:.2f}s   theta = {theta:.2f} rad")
        return wheel_patch, spoke_line, rod_line, bob_dot, time_text
 
    anim = animation.FuncAnimation(
        fig, update, frames=frame_idx, init_func=init, blit=True, interval=1000 / fps
    )
 
    if save_path:
        anim.save(save_path, fps=fps)
    else:
        plt.show()
    return anim


if __name__ == "__main__":
    params = SimParams()
    log = run_simulation(controller=open_loop_controller, duration=2.0, params=params)
    animate_cartpole(log, params=params, fps=50)