import numpy as np
from scipy.optimize import least_squares
import matplotlib.pyplot as plt
"""
geometry:
O =(0, 0)
O2 = (r1)
"""
def circle_intersection_point(self, cx1,cy1,cx2,cy2,r1,r2, branch=1):
    c1 = np.array([cx1, cy1])
    c2 = np.array([cx2, cy2])
    d = np.linalg.norm(c2 - c1)
    if ((d > r1 + r2) or d < abs(r1 - r2)):
        return False
    # Does the same thing as np.sqrt((cy2 - cy1)**2 + (cx2 - cx1)**2)
    u_hat = (c2 - c1) / d
    u_perp = np.array([-u_hat[1], u_hat[0]])
    a = (r1 ** 2 - r2 ** 2 + d ** 2)/(2*d)
    h = np.sqrt(r1 ** 2 - a ** 2)
    P = c1 + a * u_hat + branch * h * u_perp
    return P

class FourBar:
    def __init__(self, O1, O2, L1, L2, L3, L4, branch=1):
        """
        O1(actuated) and O2 are numpy.array([x, y]) that define the fixed points
        L1 is the crank length (O1 to C1)
        L2 is the rocker length (O2 to R1)
        L3 is the coupler length (R1 to C1)
        L4 is the extended length of L3 (C1 to the wheel point)
        branch: whether or not it uses the top or bottom of the wheel intersection points
        """ 
        self.O1 = O1
        self.O2 = O2
        self.L1, self.L2, self.L3, self.L4 = L1, L2, L3, L4
        self.branch = branch


    def _findC1(self, theta):
        return self.O1 + np.array([(np.cos(theta) * self.L1), (np.sin(theta) * self.L1)])

    def _findR1(self, C1):
        d = np.linalg.norm(C1 - self.O2)
        if ((d > self.L2 + self.L3) or d < abs(self.L2 - self.L3)):
            return False
        # Does the same thing as np.sqrt((cy2 - cy1)**2 + (cx2 - cx1)**2)
        u_hat = (C1- self.O2) / d
        u_perp = np.array([-u_hat[1], u_hat[0]])
        a = (self.L2 ** 2 - self.L3 ** 2 + d ** 2)/(2*d)
        h = np.sqrt(self.L2 ** 2 - a ** 2)
        P = self.O2 + a * u_hat + self.branch * h * u_perp
        
        return P

    def fwd_kin(self, theta):
        C1 = self._findC1(theta)
        R1 = self._findR1(C1)
        if R1 is False:
            return None, None, None
        u_hat = (C1 - R1)/np.linalg.norm(C1 - R1)
        W  = C1 + u_hat * self.L4
        return W, C1, R1

    def jacobian(self, theta): #a tuple containing the dx/dtheta and dy/dtheta as a vector, based on a given theta
        alpha = 1e-5
        _W1, _C1, _R1 = self.fwd_kin(theta + alpha)
        _W2, _C2, _R2 = self.fwd_kin(theta - alpha)
        if (_W1 is None) or (_W2 is None):
            return None
        dx = (_W1[0] - _W2[0]) / (2 * alpha)
        dy = (_W1[1] - _W2[1]) / (2 * alpha)
        return np.array([dx, dy])

    def calculateTorque(self, theta, F):
        J_m = self.jacobian(theta)
        if J_m is None:
            return None
        J_cm = J_m / 100.0
        torque = np.dot(F, J_cm)
        return torque
        
def plot_linkage(linkage, theta_vals_deg, target_x):
    """
    linkage: a FourBar instance (already built with the parameters you want to visualize)
    theta_vals_deg: array of crank angles IN DEGREES to sweep across
    target_x: the target straight-line x-coordinate (e.g. your robot's COM offset)
    """
    fig, ax = plt.subplots(figsize=(7, 7))
 
    path = []
    valid_thetas = []
    for theta_deg in theta_vals_deg:
        result = linkage.fwd_kin(np.radians(theta_deg))
        W, C1, R1 = result
        if W is None:
            continue
        path.append(W)
        valid_thetas.append(theta_deg)
 
    if len(path) == 0:
        print("No reachable configurations across this theta range - check link lengths/bounds.")
        return
 
    path = np.array(path)
 
    x_deviations = path[:, 0] - target_x
    sum_sq_error = np.sum(x_deviations ** 2)
    rms_error = np.sqrt(np.mean(x_deviations ** 2))
 
    ax.plot(path[:, 0], path[:, 1], 'g.-', label='Wheel path (W)', zorder=3)
    ax.axvline(target_x, color='b', linestyle='--', label='Target straight line', zorder=1)
 
    ax.text(
        0.02, 0.02,
        f"sum of squares (x-error): {sum_sq_error:.5f}\nRMS x-error: {rms_error:.5f}",
        transform=ax.transAxes,
        fontsize=9,
        verticalalignment='bottom',
        bbox=dict(facecolor='white', alpha=0.8, edgecolor='gray')
    )
 
    # draw the linkage itself at a few sample configurations for context
    sample_indices = [0, len(valid_thetas) // 2, -1]
    colors = ['gray', 'orange', 'red']
    for idx, color in zip(sample_indices, colors):
        theta_deg = valid_thetas[idx]
        W, C1, R1 = linkage.fwd_kin(np.radians(theta_deg))
        pts = np.array([linkage.O1, C1, R1, linkage.O2])
        ax.plot(pts[:, 0], pts[:, 1], '-o', color=color, alpha=0.5,
                 label=f'Linkage at theta={theta_deg:.0f} deg')
        ax.plot([C1[0], W[0]], [C1[1], W[1]], '--', color=color, alpha=0.5)
 
    ax.set_aspect('equal')
    ax.set_xlabel('x')
    ax.set_ylabel('y')
    ax.legend(fontsize=8, loc='best')
    ax.set_title(
        f'L1={linkage.L1:.2f} L2={linkage.L2:.2f} L3={linkage.L3:.2f} L4={linkage.L4:.2f}\n'
        f'O2=({linkage.O2[0]:.2f}, {linkage.O2[1]:.2f})'
    )
    ax.grid(alpha=0.3)
    plt.tight_layout()
    plt.show()
    return fig
 
 
def plot_torque_curve(linkage, theta_vals_deg, F):
    """
    linkage: a FourBar instance
    theta_vals_deg: array of crank angles IN DEGREES to sweep
    F: (Fx, Fy) ground reaction force vector, e.g. (0, robot_mass * g)
    """
    valid_thetas = []
    torques = []
 
    for theta_deg in theta_vals_deg:
        theta_rad = np.radians(theta_deg)
        tau = linkage.calculateTorque(theta_rad, F)
        if tau is None:
            continue
        valid_thetas.append(theta_deg)
        torques.append(tau)
 
    if len(torques) == 0:
        print("No reachable configurations across this theta range.")
        return
 
    torques = np.array(torques)
    valid_thetas = np.array(valid_thetas)
 
    peak_idx = np.argmax(np.abs(torques))
    peak_tau = torques[peak_idx]
    peak_theta = valid_thetas[peak_idx]
 
    fig, ax = plt.subplots(figsize=(8, 5))
    ax.plot(valid_thetas, torques, 'b.-', label='Required torque')
    ax.axhline(0, color='gray', linewidth=0.5)
    ax.scatter([peak_theta], [peak_tau], color='red', zorder=5,
               label=f'Peak: {peak_tau:.3f} N*m at theta={peak_theta:.1f} deg')
 
    ax.set_xlabel('theta (degrees)')
    ax.set_ylabel('Required torque (N*m)')
    ax.set_title(f'Torque required vs crank angle  |  F = {F}')
    ax.legend(fontsize=9)
    ax.grid(alpha=0.3)
    plt.tight_layout()
    plt.show()
 
    print(f"Peak |torque| = {abs(peak_tau):.4f} N*m at theta = {peak_theta:.1f} deg")
    return valid_thetas, torques
 

# These are the initial, starting search parameters, found in CAD
# They are in CM
x_off = 4.34 
y_off = 4.27
L1 = 12.25
L2 = 12.46
L3 = 3.22
L4 = 12.53
O1 = np.array([0, 0])
O2 = np.array([x_off, y_off])
STRAIGHTNESS_WEIGHT = 17
Y_TRAVEL_WEIGHT = 12
T_MAX_WEIGHT = 12
T_MEAN_WEIGHT = 0
Y_TRAVEL = 10 # cm
ANGLE_RANGE = [-22.5, -50] # degree
TARGET_X = 2# cm
ROBOT_MASS = 1.5#kg
G = 9.80665#N/kg
linkage = FourBar(O1, O2, L1, L2, L3, L4)
print(linkage.fwd_kin(-np.pi/5))
theta_vals = np.linspace(ANGLE_RANGE[1], ANGLE_RANGE[0], 100)
def residual(params):
    _x_off, _y_off, _L1, _L2, _L3, _L4 = params
    _O1 = np.array([0, 0])
    _O2 = np.array([_x_off, _y_off])
    linkage = FourBar(_O1, _O2, _L1, _L2, _L3, _L4)
    
    residuals = []
    W_points = []
    F = np.array([0, G * ROBOT_MASS])
    torques = []
    for theta in theta_vals:
        W, C1, R1 = linkage.fwd_kin(np.radians(theta))
        if W is None:
            residuals.append(1e3)
            continue
        t = linkage.calculateTorque(theta, F)
        if t is not None:
            torques.append(t)
        W_points.append(W)
        error = TARGET_X - W[0]
        if (ANGLE_RANGE[1] - 5 < theta < ANGLE_RANGE[0] + 5):
            error *= STRAIGHTNESS_WEIGHT
        residuals.append(error)
    if W_points:
        ys = np.array(W_points)[:, 1]
        y_travel = np.max(ys) - np.min(ys)
    else:
        y_travel = 0.0
   
    torques = np.array(torques)
    y_error = max(0,(Y_TRAVEL - y_travel)) * Y_TRAVEL_WEIGHT
    residuals.append(y_error)
    residuals.append(np.max(torques) * T_MAX_WEIGHT)
    residuals.append(np.mean(torques) * T_MEAN_WEIGHT)
    return residuals

result = least_squares(residual, x0=[x_off, y_off, L1, L2, L3, L4], 
                       bounds=([0.1,  0.1, 0.1, 0.1, 0.1, 0.1], [8.0, 8.0, 25.0, 25.0, 10.0, 30.0]))

print(result)




if __name__ == "__main__":
    # quick sanity check with your validated parameters
    theta_vals_deg = np.linspace(ANGLE_RANGE[1], ANGLE_RANGE[0], 100)
    O1 = np.array([0, 0])
    O2 = np.array([x_off, y_off])
    linkage_test = FourBar(O1, O2, L1=L1, L2=L2, L3=L3, L4=L4)
    plot_linkage(linkage_test, theta_vals_deg, target_x=0.0)
 
    _x_off, _y_off, _L1, _L2, _L3, _L4 = result.x
    O2 = np.array([_x_off, _y_off])
    linkage = FourBar(O1, O2, L1=_L1, L2=_L2, L3=_L3, L4=_L4)
    plot_linkage(linkage, theta_vals_deg, target_x=TARGET_X)
    F = np.array([0, ROBOT_MASS * G])
    for td in np.linspace(ANGLE_RANGE[1], ANGLE_RANGE[0], 100):
        J = linkage.jacobian(np.radians(td))
        if J is not None:
            continue
            # print(td, np.linalg.norm(J))
    plot_torque_curve(linkage, theta_vals_deg, F)
