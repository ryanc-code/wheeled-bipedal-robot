"""
Symbolic derivation of theta_ddot(theta, theta_dot, tau) for the wheeled
chassis (real chassis inertia I_com, real wheel with I_w, r, m_w).

Each equation here is exactly what you derived by hand - this just lets
sympy handle the elimination algebra instead of doing it manually.
"""

import sympy as sp

# --- symbols ---
theta, theta_dot, theta_ddot = sp.symbols('theta theta_dot theta_ddot', real=True)
x_c_ddot = sp.symbols('x_c_ddot', real=True)
H, V = sp.symbols('H V', real=True)
tau = sp.symbols('tau', real=True)
M, m, l, g, I_com, I_w, m_w, r = sp.symbols('M m l g I_com I_w m_w r', positive=True)

sin_t = sp.sin(theta)
cos_t = sp.cos(theta)

# chassis COM acceleration (pivot-to-COM geometry, same as your point-mass derivation)
x_g_ddot = x_c_ddot + l * theta_dot**2 * sin_t - l * theta_ddot * cos_t
y_g_ddot = -l * theta_dot**2 * cos_t - l * theta_ddot * sin_t

# --- the four equations you derived, entered exactly as-is ---

# 1. chassis COM, x
eq_H = sp.Eq(H, m * x_g_ddot)

# 2. chassis COM, y
eq_V = sp.Eq(V, m * g + m * y_g_ddot)

# 3. chassis rotation about its own COM, including motor reaction torque
eq_theta = sp.Eq(I_com * theta_ddot, l * sin_t * V + l * cos_t * H - tau)

# 4. wheel equation (your x_c_ddot = (tau - r*H) / (I_w/r + r*m_w), rearranged to Eq form)
eq_wheel = sp.Eq(x_c_ddot, (tau - r * H) / (I_w / r + r * m_w))

# --- solve the system for theta_ddot and x_c_ddot (H, V eliminated) ---
solution = sp.solve([eq_H, eq_V, eq_theta, eq_wheel], [H, V, theta_ddot, x_c_ddot], dict=True)

assert len(solution) == 1, "expected a unique solution"
sol = solution[0]

theta_ddot_expr = sp.simplify(sol[theta_ddot])
x_c_ddot_expr = sp.simplify(sol[x_c_ddot])

print("theta_ddot =")
sp.pprint(theta_ddot_expr)
print()
print("x_c_ddot =")
sp.pprint(x_c_ddot_expr)

print()
print("--- sanity check: I_com -> 0 should recover a form matching the point-mass result ---")
theta_ddot_pointmass_limit = sp.simplify(theta_ddot_expr.subs(I_com, 0))
sp.pprint(theta_ddot_pointmass_limit)

# --- convert the verified symbolic result into a fast callable numpy function ---
theta_ddot_func = sp.lambdify(
    (theta, theta_dot, tau, m, l, g, I_com, I_w, m_w, r),
    theta_ddot_expr, 'numpy'
)
x_c_ddot_func = sp.lambdify(
    (theta, theta_dot, tau, m, l, g, I_com, I_w, m_w, r),
    x_c_ddot_expr, 'numpy'
)

if __name__ == "__main__":
    # quick numerical spot-check with representative parameters
    import numpy as np
    test = dict(theta=0.05, theta_dot=0.0, tau=0.0,
                m=1.5, l=0.10, g=9.81,
                I_com=0.01, I_w=0.0005, m_w=0.2, r=0.035)
    print()
    print("Numerical spot check at theta=0.05 rad, all else at rest, tau=0:")
    print("theta_ddot =", theta_ddot_func(*test.values()))
    print("x_c_ddot   =", x_c_ddot_func(*test.values()))