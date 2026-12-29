import math

# ==========================================
# SCARA ROBOT CONFIGURATION
# ==========================================

LINK1 = 260.0                 # Link 1 length in mm
LINK2 = 165.0                 # Link 2 length in mm
Z_MAX_TRAVEL = 300.0          # Maximum Z-axis travel in mm

MOTOR_STEPS_PER_REV = 200     # NEMA 17 full steps per revolution
MICROSTEPS = 1               # Full-step operation
GEAR_RATIO_J1 = 25.0           # Joint 1 gear ratio
GEAR_RATIO_J2 = 10.0           # Joint 2 gear ratio

LEAD_SCREW_STARTS = 4
LEAD_SCREW_PITCH = 2.0        # mm
LEAD_PER_REV = LEAD_SCREW_STARTS * LEAD_SCREW_PITCH

STEPS_PER_DEGREE_J1 = (
    MOTOR_STEPS_PER_REV * MICROSTEPS * GEAR_RATIO_J1 / 360.0
)

STEPS_PER_DEGREE_J2 = (
    MOTOR_STEPS_PER_REV * MICROSTEPS * GEAR_RATIO_J2 / 360.0
)

STEPS_PER_MM_Z = (
    MOTOR_STEPS_PER_REV * MICROSTEPS / LEAD_PER_REV
)

CUBE_SIZE = 10.0              # Workpiece size in mm


# ==========================================
# INVERSE KINEMATICS
# ==========================================

def inverse_kinematics(x, y):
    """
    Calculate SCARA joint angles from an XY coordinate.
    Returns joint 1 and joint 2 angles in degrees.
    """

    distance_squared = x**2 + y**2

    cos_theta2 = (
        distance_squared - LINK1**2 - LINK2**2
    ) / (2 * LINK1 * LINK2)

    if cos_theta2 < -1.0 or cos_theta2 > 1.0:
        raise ValueError(
            "Target is outside the robot's reachable workspace!"
        )

    # Elbow-up solution
    theta2 = math.acos(cos_theta2)

    theta1 = math.atan2(y, x) - math.atan2(
        LINK2 * math.sin(theta2),
        LINK1 + LINK2 * math.cos(theta2)
    )

    return math.degrees(theta1), math.degrees(theta2)


# ==========================================
# MOTOR STEP CALCULATIONS
# ==========================================

def calculate_motor_steps(theta1, theta2, z):
    """
    Convert joint angles and Z height into motor steps.
    Z is measured from the bottom of the Z-axis travel.
    """

    j1_steps = round(theta1 * STEPS_PER_DEGREE_J1)
    j2_steps = round(theta2 * STEPS_PER_DEGREE_J2)
    z_steps = round(z * STEPS_PER_MM_Z)

    return j1_steps, j2_steps, z_steps


# ==========================================
# SCARA SIMULATION
# ==========================================

def simulate_move(x, y, z):
    print("\n" + "=" * 45)
    print("         SCARA ROBOT SIMULATION")
    print("=" * 45)

    print(f"Target X: {x:.2f} mm")
    print(f"Target Y: {y:.2f} mm")
    print(f"Target Z: {z:.2f} mm")

    if z < 0 or z > Z_MAX_TRAVEL:
        print("\nERROR: Z coordinate is outside travel limits!")
        return

    try:
        theta1, theta2 = inverse_kinematics(x, y)

        j1_steps, j2_steps, z_steps = calculate_motor_steps(
            theta1, theta2, z
        )

        print("\n--- INVERSE KINEMATICS ---")
        print(f"Joint 1 angle: {theta1:.2f} degrees")
        print(f"Joint 2 angle: {theta2:.2f} degrees")

        print("\n--- MOTOR STEP CALCULATIONS ---")
        print(f"Joint 1 motor steps: {j1_steps}")
        print(f"Joint 2 motor steps: {j2_steps}")
        print(f"Z-axis motor steps: {z_steps}")

        print("\n--- ROBOT INFORMATION ---")
        print(f"Maximum theoretical reach: {LINK1 + LINK2:.2f} mm")
        print(f"Minimum theoretical reach: {abs(LINK1 - LINK2):.2f} mm")
        print(f"Z-axis lead per revolution: {LEAD_PER_REV:.2f} mm")
        print(f"Z-axis steps per mm: {STEPS_PER_MM_Z:.2f}")

        print("\nSIMULATION SUCCESSFUL!")
        print("No Arduino connection is required.")

    except ValueError as error:
        print(f"\nERROR: {error}")

    print("=" * 45)


# ==========================================
# MAIN PROGRAM
# ==========================================

def main():
    print("\n=========================================")
    print("       SCARA ROBOT CONTROL SYSTEM")
    print("=========================================")
    print("Simulation mode - no hardware required")
    print(f"Link 1: {LINK1} mm")
    print(f"Link 2: {LINK2} mm")
    print(f"Z-axis travel: {Z_MAX_TRAVEL} mm")
    print(f"Lead screw lead: {LEAD_PER_REV} mm/revolution")

    while True:
        print("\nEnter target coordinates.")

        try:
            x_input = input("Enter X (mm), or Q to quit: ")

            if x_input.strip().lower() == "q":
                print("Exiting SCARA simulation.")
                break

            x = float(x_input)
            y = float(input("Enter Y (mm): "))
            z = float(input("Enter Z (mm): "))

            simulate_move(x, y, z)
            

        except ValueError:
            print("Invalid input. Please enter numeric coordinates.")

        except KeyboardInterrupt:
            print("\nSimulation stopped.")
            break


if __name__ == "__main__":
    main()