import math

# Given data
rpm = 120.0
rise = 0.009525
delta_theta = 1e-5

# Convert rpm to angular velocity
omega = rpm * (2.0 * math.pi / 60.0)

# Convert angles to radians
theta_rise = 40.0 * math.pi / 180.0
theta_transition = 15.0 * math.pi / 180.0
theta_target = 30.0 * math.pi / 180.0
theta_mid = (theta_transition + theta_target) / 2.0

# Calibration constant
C = rise / (theta_rise ** 2.5)

first_failure = None
second_failure = None

i = 1

while True:
    theta_i = 0.01 + (i - 1) * delta_theta

    if theta_i > theta_target:
        break

    valid = (
        theta_i - delta_theta >= 0.01
        and theta_i + delta_theta <= theta_target
        and theta_i >= theta_transition
    )

    if valid:
        # Analytical acceleration, always using exponent 2.4
        y_ddot_A = (
            C * omega**2 * 2.4 * (2.4 - 1.0) * theta_i**(2.4 - 2.0)
        )

        # Piecewise numerical displacement at theta_i + delta_theta
        theta_plus = theta_i + delta_theta
        if theta_plus < theta_transition:
            y_plus = C * theta_plus**2.4
        else:
            y_plus = C * theta_plus**2.5

        # Piecewise numerical displacement at theta_i
        if theta_i < theta_transition:
            y_curr = C * theta_i**2.4
        else:
            y_curr = C * theta_i**2.5

        # Piecewise numerical displacement at theta_i - delta_theta
        theta_minus = theta_i - delta_theta
        if theta_minus < theta_transition:
            y_minus = C * theta_minus**2.4
        else:
            y_minus = C * theta_minus**2.5

        # Numerical acceleration
        y_ddot_B = omega**2 * (y_plus - 2.0 * y_curr + y_minus) / delta_theta**2

        # Relative error
        e_i = abs(y_ddot_A - y_ddot_B) / abs(y_ddot_A)

        # Rule selection by priority: Rule 3 > Rule 2 > Rule 1
        rule_id = None

        if theta_i >= theta_mid and e_i > 1e-8:
            rule_id = 3
        elif e_i > 1e-7:
            rule_id = 2
        elif y_ddot_A <= 0.0:
            rule_id = 1

        # Record first failure, then second failure only if rule_id differs from first
        if rule_id is not None:
            if first_failure is None:
                first_failure = (i, rule_id)
            elif second_failure is None and rule_id != first_failure[1]:
                second_failure = (i, rule_id)
                break

    i += 1

if second_failure is not None:
    result = second_failure[0]
else:
    result = -1

print(result)