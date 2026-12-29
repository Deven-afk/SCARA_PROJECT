import math

# ==========================================
# SCARA ROBOT CONFIGURATION
# All distances are in millimetres
# ==========================================

LINK1 = 260.0
LINK2 = 165.0
Z_TRAVEL = 300.0

BASE_X = 0.0
BASE_Y = 0.0

# Example workpiece position.
# Change these to your actual workpiece coordinates.
WORKPIECE_X = 0
WORKPIECE_Y = 425 
WORKPIECE_BOTTOM_Z = 0.0

CUBE_SIZE = 10.0

# Extra horizontal distance from Link 2's endpoint
# to the gripping point, measured along Link 2.
GRIPPER_OFFSET = 0.0  # CHANGE THIS if needed

# Stepper motor configuration
MOTOR_STEPS_PER_REV = 200
MICROSTEPS = 1

# Direct drive = 1.0
# For a gearbox, enter its reduction ratio instead.
GEAR_RATIO_J1 = 5.0
GEAR_RATIO_J2 = 1.0

# Joint angles when the robot is at its home position.
HOME_J1_DEG = 0.0
HOME_J2_DEG = 0.0

# +1 or -1 depending on motor direction and wiring
MOTOR_DIRECTION_J1 = 1
MOTOR_DIRECTION_J2 = -1

# Elbow-up solution: positive theta2 branch
ELBOW_UP = True


# ==========================================
# INVERSE KINEMATICS
# ==========================================

def calculate_ik(x, y):
    # Effective length to the gripping point
    l1 = LINK1
    l2 = LINK2 + GRIPPER_OFFSET

    if l1 <= 0 or l2 <= 0:
        raise ValueError("Link lengths must be positive.")

    # Distance from robot base to target
    distance = math.hypot(x - BASE_X, y - BASE_Y)

    # Reachability check
    min_reach = abs(l1 - l2)
    max_reach = l1 + l2

    print("\n--- REACHABILITY ---")
    print(f"Target distance: {distance:.2f} mm")
    print(f"Minimum reach:   {min_reach:.2f} mm")
    print(f"Maximum reach:   {max_reach:.2f} mm")

    if distance < min_reach - 1e-9 or distance > max_reach + 1e-9:
        raise ValueError(
            "Target is outside the robot's reachable workspace."
        )

    # Joint 2 angle
    cos_theta2 = (
        distance**2 - l1**2 - l2**2
    ) / (2.0 * l1 * l2)

    # Protect against floating-point errors
    cos_theta2 = max(-1.0, min(1.0, cos_theta2))

    if ELBOW_UP:
        theta2 = math.acos(cos_theta2)
    else:
        theta2 = -math.acos(cos_theta2)

    # Joint 1 angle
    theta1 = (
        math.atan2(y - BASE_Y, x - BASE_X)
        - math.atan2(
            l2 * math.sin(theta2),
            l1 + l2 * math.cos(theta2)
        )
    )

    return math.degrees(theta1), math.degrees(theta2)


# ==========================================
# ANGLES TO STEPPER MOTOR STEPS
# ==========================================

def angle_to_steps(angle_deg, home_deg, gear_ratio, direction):
    if gear_ratio <= 0:
        raise ValueError("Gear ratio must be positive.")

    motor_steps_per_joint_rev = (
        MOTOR_STEPS_PER_REV * MICROSTEPS * gear_ratio
    )

    joint_angle_change = angle_deg - home_deg

    steps = (
        joint_angle_change
        / 360.0
        * motor_steps_per_joint_rev
        * direction
    )

    return round(steps)


# ==========================================
# MAIN PROGRAM
# ==========================================

def main():
    # Target: centre of the TOP face of the cube
    target_x = WORKPIECE_X
    target_y = WORKPIECE_Y
    target_z = WORKPIECE_BOTTOM_Z + CUBE_SIZE

    # Check vertical workspace
    if not 0 <= target_z <= Z_TRAVEL:
        raise ValueError(
            f"Target Z={target_z} mm is outside "
            f"the configured Z travel of 0 to {Z_TRAVEL} mm."
        )

    print("========== SCARA INVERSE KINEMATICS ==========")
    print(f"Link 1: {LINK1} mm")
    print(f"Link 2: {LINK2} mm")
    print(f"Workpiece: {CUBE_SIZE} x {CUBE_SIZE} x {CUBE_SIZE} mm")
    print(f"Target X: {target_x:.2f} mm")
    print(f"Target Y: {target_y:.2f} mm")
    print(f"Target Z: {target_z:.2f} mm")

    # Calculate joint angles
    theta1, theta2 = calculate_ik(target_x, target_y)

    # Convert joint angles to motor steps
    steps_j1 = angle_to_steps(
        theta1, HOME_J1_DEG,
        GEAR_RATIO_J1, MOTOR_DIRECTION_J1
    )

    steps_j2 = angle_to_steps(
        theta2, HOME_J2_DEG,
        GEAR_RATIO_J2, MOTOR_DIRECTION_J2
    )

    print("\n========== JOINT RESULTS ==========")
    print(f"Theta 1: {theta1:.3f} degrees")
    print(f"Theta 2: {theta2:.3f} degrees")

    print("\n========== STEPPER COMMANDS ==========")
    print(f"Joint 1 steps: {steps_j1}")
    print(f"Joint 2 steps: {steps_j2}")

    print("\n========== Z AXIS ==========")
    print(f"Target Z position: {target_z:.2f} mm")
    print("Z-axis steps not calculated because its")
    print("lead screw pitch and motor configuration are unknown.")

    print("\nNOTE: Step counts are relative to the configured")
    print("home angles. Home the robot before executing moves.")
    print("These values are calculated only; no motors are moved.")


if __name__ == "__main__":
    try:
        main()
    except ValueError as error:
        print(f"\nERROR: {error}")