import numpy as np

# Constants
omega = np.float64(20.0)
m = np.float64(0.6)
h = np.float64(0.02)
k = np.float64(6000.0)

# Angular grid
N = 200000
theta = 2.0 * np.pi * np.arange(N, dtype=np.float64) / N

# Phase angles in radians
beta_r, beta_d, beta_f = np.deg2rad([140.0, 40.0, 140.0])

# Arrays
y = np.zeros(N, dtype=np.float64)
d2y_dtheta2 = np.zeros(N, dtype=np.float64)
FL = np.zeros(N, dtype=np.float64)

# Build displacement, second derivative, and process load
for i, th in enumerate(theta):
    if 0.0 <= th < beta_r:
        u = th / beta_r
        y[i] = h * (u - np.sin(2.0 * np.pi * u) / (2.0 * np.pi))
        d2y_dtheta2[i] = (2.0 * np.pi * h / beta_r**2) * np.sin(2.0 * np.pi * u)
        FL[i] = 35.0 + 6.0 * np.sin(np.pi * u)

    elif beta_r <= th < beta_r + beta_d:
        y[i] = h
        d2y_dtheta2[i] = 0.0
        FL[i] = 42.0

    elif beta_r + beta_d <= th < beta_r + beta_d + beta_f:
        u = (th - (beta_r + beta_d)) / beta_f
        y[i] = h * (1.0 - u + np.sin(2.0 * np.pi * u) / (2.0 * np.pi))
        d2y_dtheta2[i] = -(2.0 * np.pi * h / beta_f**2) * np.sin(2.0 * np.pi * u)
        FL[i] = 32.0 + 5.0 * np.cos(2.0 * np.pi * u)

    else:
        y[i] = 0.0
        d2y_dtheta2[i] = 0.0
        FL[i] = 38.0

# Acceleration
a = omega**2 * d2y_dtheta2

# Contact force model
def contact_force(F0: float) -> np.ndarray:
    return F0 + k * y - FL - m * a

# Feasibility check
def feasible(F0: float) -> bool:
    return np.min(contact_force(F0)) >= 15.0

# Helper function to identify the phase of an angle
def phase_of_angle(th: float) -> str:
    if 0.0 <= th < beta_r:
        return "rise"
    elif beta_r <= th < beta_r + beta_d:
        return "first dwell"
    elif beta_r + beta_d <= th < beta_r + beta_d + beta_f:
        return "return"
    else:
        return "second dwell"

# Binary search for F0_min
low = np.float64(0.0)
high = np.float64(200.0)

while (high - low) > 1e-6:
    mid = (low + high) / 2.0
    if feasible(mid):
        high = mid
    else:
        low = mid

F0_min = high

# Recompute contact force using F0_min
Fc = contact_force(F0_min)

# Compute extrema
Fc_min = np.min(Fc)
Fc_max = np.max(Fc)

# Smallest indices of extrema
i_min = np.where(Fc == Fc_min)[0][0]
i_max = np.where(Fc == Fc_max)[0][0]

# Determine phases
phase_min = phase_of_angle(theta[i_min])
phase_max = phase_of_angle(theta[i_max])

# Final rule
if (Fc_max - F0_min) > 80.0 and phase_min == "rise" and phase_max == "return":
    result = Fc_max
else:
    result = F0_min

print(f"{result:.3f}")