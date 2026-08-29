from dataclasses import dataclass, field
import numpy as np

@dataclass
class SimParams:
    M: float = 2.0
    m: float = 0.5
    l: float = 0.5
    I: float = 1/2 * m * l ** 2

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
        self.params = params or SimParams
        self.dt = dt
        self._initial_state = initial_state or CartPoleState()
        self.state = CartPoleState(**self._initial_state.__dict__)
        self.t=0.0

    def reset(self):
        self.state = CartPoleState(**self._initial_state.__dict__)
        self.t = 0.0
        return self.state
    
    def _derivatives(self, s: np.ndarray, F: float) -> np.ndarray:
        theta, theta_dot, x_c, x_c_dot = s
        M, m, l, I = self.params.M, self.params.m, self.params.l, self.params.I

        sin_t = np.sin(theta)
        cos_t = np.cos(theta)

        # det = (M + m) * (m * l ** 2 + I) - ( (-m * l * cos_t) * (m * l * cos_t))
        # x_c_ddot = ((F-m * l * theta_dot**2 * sin_t) * (m * l ** 2 +))

        det = (M + m) * l - (m * l * cos_t ** 2)

        x_c_ddot= (F-m * l * theta_dot**2 * sin_t) * l - (-m * l * cos_t) * (9.81 * sin_t) / det

        theta_ddot = ((M + m) * 9.81 * sin_t) - (-cos_t * (F - m * l * theta_dot ** 2 * sin_t)) / det

        return np.array([theta_dot, theta_ddot, x_c_dot, x_c_ddot])

    def step(self, F: float, substeps: int = 1) -> CartPoleState:
        """Advance the simulation by self.dt using RK4, applying constant force F over the interval."""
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
    F = 5 * state.theta
    print(state.theta)
    return F
 
 
def run_simulation(controller=closed_loop_controller, duration: float = 5.0, dt: float = 0.002,
                    params: SimParams = None, initial_state: CartPoleState = None):
    """
    Runs the sim for `duration` seconds, calling controller(state, t) -> F
    every step. Returns arrays of time, theta, theta_dot, x_c, x_c_dot, F
    for plotting/analysis.
    """
    sim = CartPoleSim(params=params, initial_state=initial_state, dt=dt)
    steps = int(duration / dt)
 
    log = {k: np.zeros(steps) for k in ["t", "theta", "theta_dot", "x_c", "x_c_dot", "F"]}
 
    for i in range(steps):
        F = controller(sim.state, sim.t)
        F = closed_loop_controller(sim.state, sim.t)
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
    of the cart and pendulum. Pass save_path='out.mp4' or 'out.gif' to save
    instead of showing live (mp4 needs ffmpeg installed, gif needs pillow).
    """
    import matplotlib.pyplot as plt
    import matplotlib.animation as animation
    import matplotlib.patches as patches
 
    dt = log["t"][1] - log["t"][0]
    skip = max(1, int(round(1 / (fps * dt))))
    frame_idx = list(range(0, len(log["t"]), skip))
 
    l = params.l
    x_range = max(1.5, float(np.max(np.abs(log["x_c"]))) + l + 0.5)
 
    fig, ax = plt.subplots(figsize=(7, 5))
    ax.set_xlim(-x_range, x_range)
    ax.set_ylim(-l - 0.3, l + 0.3)
    ax.set_aspect("equal")
    ax.axhline(0, color="gray", linewidth=0.5)
    ax.set_xlabel("x (m)")
    ax.set_title("Cart-pole simulation")
 
    cart_w, cart_h = 0.3, 0.15
    cart_patch = patches.Rectangle((0, 0), cart_w, cart_h, fc="steelblue", ec="black")
    ax.add_patch(cart_patch)
    rod_line, = ax.plot([], [], "k-", linewidth=2)
    bob_dot, = ax.plot([], [], "o", color="darkorange", markersize=12)
    time_text = ax.text(0.02, 0.95, "", transform=ax.transAxes)
 
    def init():
        cart_patch.set_xy((-cart_w / 2, -cart_h / 2))
        rod_line.set_data([], [])
        bob_dot.set_data([], [])
        time_text.set_text("")
        return cart_patch, rod_line, bob_dot, time_text
 
    def update(i):
        xc = log["x_c"][i]
        theta = log["theta"][i]
        cart_patch.set_xy((xc - cart_w / 2, -cart_h / 2))
        bob_x = xc - l * np.sin(theta)
        bob_y = l * np.cos(theta)
        rod_line.set_data([xc, bob_x], [0, bob_y])
        bob_dot.set_data([bob_x], [bob_y])
        time_text.set_text(f"t = {log['t'][i]:.2f}s   theta = {theta:.2f} rad")
        return cart_patch, rod_line, bob_dot, time_text
 
    anim = animation.FuncAnimation(
        fig, update, frames=frame_idx, init_func=init, blit=True, interval=1000 / fps
    )
 
    if save_path:
        anim.save(save_path, fps=fps)
    else:
        plt.show()
    return anim
 
 
if __name__ == "__main__":
    import matplotlib.pyplot as plt
 
    # Example: swap this out for your own PID / LQR / whatever controller.
    # Signature must be: controller(state: CartPoleState, t: float) -> float (force in N)
    params = SimParams()
    log = run_simulation(controller=open_loop_controller, duration=2.0, params=params)
 
    fig, axes = plt.subplots(3, 1, figsize=(8, 8), sharex=True)
    axes[0].plot(log["t"], log["theta"])
    axes[0].set_ylabel("theta (rad)")
    axes[0].axhline(0, color="gray", linewidth=0.5)
 
    axes[1].plot(log["t"], log["x_c"])
    axes[1].set_ylabel("x_c (m)")
 
    axes[2].plot(log["t"], log["F"])
    axes[2].set_ylabel("F (N)")
    axes[2].set_xlabel("time (s)")
 
    plt.tight_layout()
    plt.show()
 
    # Visualize the actual cart + pendulum motion
    animate_cartpole(log, params=params, fps=50)
 






