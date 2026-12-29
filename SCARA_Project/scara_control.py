
import math
import time
import serial

# ==========================================
# SCARA CONFIGURATION
# ==========================================

LINK1 = 260.0
LINK2 = 165.0
GRIPPER_OFFSET = 0.0  # Extra length along Link 2

BASE_X = 0.0
BASE_Y = 0.0

Z_TRAVEL_MM = 300.0

# Height of the Z home switch in robot coordinates.
# Set 300 if the switch is at the TOP of the travel.
# Set 0 if the switch is at the BOTTOM.
Z_HOME_COORD_MM = 300.0

# Set these to the measured joint angles when each
# arm joint is sitting on its home switch.
HOME_J1_DEG = 0.0
HOME_J2_DEG = 0.0

# Positive mathematical joint rotation mapped to
# electrical motor-step direction: +1 or -1.
MOTOR_DIRECTION_J1 = 1
MOTOR_DIRECTION_J2 = 1

# +1 means electrical positive steps move Z upward.
Z_MOTOR_DIRECTION = 1

MOTOR_STEPS_PER_REV = 200
MICROSTEPS = 1
GEAR_RATIO_J1 = 1.0
GEAR_RATIO_J2 = 1.0
GEAR_RATIO_Z = 1.0

# Assumed screw LEAD: millimetres of travel per revolution.
# Confirm this on your actual screw.
Z_LEAD_MM_PER_REV = 8.0

# Arduino USB serial port
SERIAL_PORT = "/dev/ttyACM0"
BAUD_RATE = 115200

CUBE_SIZE_MM = 10.0

# ==========================================
# SERIAL CONNECTION
# ==========================================

def connect_arduino():
    connection = serial.Serial(
        SERIAL_PORT,
        BAUD_RATE,
        timeout=1
    )

    # Opening serial normally resets an Arduino Uno.
    time.sleep(2)
    connection.reset_input_buffer()

    print("Connected to Arduino:", SERIAL_PORT)
    return connection


def send_and_wait(connection, command, expected):
    print(">>", command)
    connection.write((command + "\n").encode())

    while True:
        line = connection.readline().decode(
            errors="replace"
        ).strip()

        if not line:
            continue

        print("Arduino:", line)

        if line == expected:
            return True

        if line.startswith("ERR"):
            return False


# ==========================================
# INVERSE KINEMATICS
# ==========================================

def inverse_kinematics(x, y):
    # Convert world coordinates into base-relative coordinates.
    x -= BASE_X
    y -= BASE_Y

    l1 = LINK1
    l2 = LINK2 + GRIPPER_OFFSET

    if l1 <= 0 or l2 <= 0:
        raise ValueError("Invalid link or gripper length.")

    distance = math.hypot(x, y)

    min_reach = abs(l1 - l2)
    max_reach = l1 + l2

    if distance < min_reach - 1e-9:
        raise ValueError("Target is too close to the base.")

    if distance > max_reach + 1e-9:
        raise ValueError("Target is outside maximum reach.")

    cos_theta2 = (
        x*x + y*y - l1*l1 - l2*l2
    ) / (2.0 * l1 * l2)

    cos_theta2 = max(-1.0, min(1.0, cos_theta2))

    # Elbow-up solution
    theta2 = math.acos(cos_theta2)

    theta1 = (
        math.atan2(y, x)
        - math.atan2(
            l2 * math.sin(theta2),
            l1 + l2 * math.cos(theta2)
        )
    )

    return math.degrees(theta1), math.degrees(theta2)


# ==========================================
# ANGLES TO MOTOR STEPS
# ==========================================

def angle_to_steps(angle, home_angle, gear, direction):
    if gear <= 0:
        raise ValueError("Gear ratio must be positive.")

    steps_per_joint_revolution = (
        MOTOR_STEPS_PER_REV * MICROSTEPS * gear
    )

    delta_angle = angle - home_angle

    return round(
        delta_angle / 360.0
        * steps_per_joint_revolution
        * direction
    )


def xyz_to_steps(x, y, z):
    if not 0.0 <= z <= Z_TRAVEL_MM:
        raise ValueError(
            f"Z must be between 0 and {Z_TRAVEL_MM} mm."
        )

    theta1, theta2 = inverse_kinematics(x, y)

    steps1 = angle_to_steps(
        theta1, HOME_J1_DEG,
        GEAR_RATIO_J1, MOTOR_DIRECTION_J1
    )

    steps2 = angle_to_steps(
        theta2, HOME_J2_DEG,
        GEAR_RATIO_J2, MOTOR_DIRECTION_J2
    )

    z_steps_per_mm = (
        MOTOR_STEPS_PER_REV
        * MICROSTEPS
        * GEAR_RATIO_Z
        / Z_LEAD_MM_PER_REV
    )

    steps_z = round(
        (z - Z_HOME_COORD_MM)
        * z_steps_per_mm
        * Z_MOTOR_DIRECTION
    )

    return theta1, theta2, steps1, steps2, steps_z


# ==========================================
# MOVEMENT COMMANDS
# ==========================================

def move_xyz(connection, x, y, z):
    theta1, theta2, s1, s2, sz = xyz_to_steps(x, y, z)

    print("\n--- TARGET ---")
    print(f"X = {x:.2f} mm")
    print(f"Y = {y:.2f} mm")
    print(f"Z = {z:.2f} mm")

    print("\n--- INVERSE KINEMATICS ---")
    print(f"Theta 1 = {theta1:.3f} degrees")
    print(f"Theta 2 = {theta2:.3f} degrees")

    print("\n--- MOTOR TARGETS ---")
    print(f"Joint 1 = {s1} steps")
    print(f"Joint 2 = {s2} steps")
    print(f"Z axis  = {sz} steps")

    command = f"GOTO {s1} {s2} {sz}"

    if not send_and_wait(connection, command, "OK GOTO"):
        print("Movement failed. Check the Arduino output.")
        return


def main():
    connection = connect_arduino()
    homed = False

    print("\nSCARA COMMAND INTERFACE")
    print("HOME")
    print("MOVE x y z")
    print("MOVE_TOP x y cube_bottom_z")
    print("STATUS")
    print("QUIT")

    try:
        while True:
            text = input("\nSCARA> ").strip()
            parts = text.split()

            if not parts:
                continue

            command = parts[0].upper()

            if command == "QUIT":
                break

            elif command == "HOME":
                homed = False
                homed = send_and_wait(
                    connection, "HOME", "OK HOME"
                )

            elif command == "STATUS":
                connection.write(b"STATUS\n")
                print(connection.readline().decode().strip())

            elif command in ("MOVE", "MOVE_TOP"):
                required = 4

                if len(parts) != required:
                    print("Incorrect number of arguments.")
                    continue

                try:
                    x = float(parts[1])
                    y = float(parts[2])
                    z = float(parts[3])

                    if command == "MOVE_TOP":
                        z += CUBE_SIZE_MM

                    if not homed:
                        print("Run HOME successfully first.")
                        continue

                    move_xyz(connection, x, y, z)

                except ValueError as error:
                    print("Invalid target:", error)

            else:
                print("Unknown command.")

    finally:
        connection.close()
        print("Serial connection closed.")


if __name__ == "__main__":
    main()
