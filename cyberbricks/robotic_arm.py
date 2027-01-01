import __main__
import time
import rc_module

rc_module.rc_slave_init()
servos = ServosController()
motors = MotorsController()

LEFT_Y_MIDPOINT = 2181
RIGHT_Y_MIDPOINT = 2053
RIGHT_SINGLE_MIDPOINT = 1895
DEADZONE = 250

ROTATE_SPEED = 768
ARM_FLEX_SPEED = 10

STARTUP_SETTLE_MS = 300
MIN_VALID_PACKETS = 5


def _stop_motors_and_claw():
    motors.set_speed(2, 0)  # Rotation
    servos.set_speed(3, 0)  # Claw


def _stop_all():
    _stop_motors_and_claw()
    servos.set_angle_step(1, 0)  # Lower Arm
    servos.set_angle_step(2, 0)  # Upper arm


def _axis_zone(value, midpoint, deadzone):
    if value > (midpoint + deadzone):
        return 1
    if value < (midpoint - deadzone):
        return -1
    return 0


def _apply_arm_zone(servo_id, zone, prev_zone):
    if zone == prev_zone:
        return prev_zone
    if zone == 1:
        servos.set_angle_stepping(servo_id, 180, ARM_FLEX_SPEED)
    elif zone == -1:
        servos.set_angle_stepping(servo_id, 0, ARM_FLEX_SPEED)
    else:
        servos.set_angle_step(servo_id, 0)
    return zone


# Let power rails and radio link settle before driving the bus
time.sleep_ms(STARTUP_SETTLE_MS)

valid_packets = 0
last_l3_zone = None
last_r3_zone = None
last_l1_zone = None
last_r1_zone = None
armed = False

while True:
    rc_data = rc_module.rc_slave_data()

    if rc_data and len(rc_data) >= 6:
        valid_packets += 1

        # Wait for a few consecutive valid frames before engaging outputs
        if valid_packets < MIN_VALID_PACKETS:
            time.sleep_ms(10)
            continue

        L1_adc = rc_data[0]
        L3_adc = rc_data[2]
        R1_adc = rc_data[3]
        R3_adc = rc_data[5]

        # Rotate the full robot (latch on zone change)
        if L1_adc > 3000:
            l1_zone = 1
        elif L1_adc < 1000:
            l1_zone = -1
        else:
            l1_zone = 0

        if l1_zone != last_l1_zone:
            if l1_zone == 1:
                motors.set_speed(2, ROTATE_SPEED)
            elif l1_zone == -1:
                motors.set_speed(2, -ROTATE_SPEED)
            else:
                motors.set_speed(2, 0)
            last_l1_zone = l1_zone

        # Lower arm
        l3_zone = _axis_zone(L3_adc, LEFT_Y_MIDPOINT, DEADZONE)
        last_l3_zone = _apply_arm_zone(1, l3_zone, last_l3_zone)

        # Claw (latch on zone change)
        r1_zone = _axis_zone(R1_adc, RIGHT_SINGLE_MIDPOINT, DEADZONE)
        if r1_zone != last_r1_zone:
            if r1_zone == 1:
                servos.set_speed(3, 50)
            elif r1_zone == -1:
                servos.set_speed(3, -50)
            else:
                servos.set_speed(3, 0)
            last_r1_zone = r1_zone

        # Upper arm
        r3_zone = _axis_zone(R3_adc, RIGHT_Y_MIDPOINT, DEADZONE)
        last_r3_zone = _apply_arm_zone(2, r3_zone, last_r3_zone)

        armed = True
        servos.timing_proc()
    else:
        valid_packets = 0
        # Only call _stop_all() after we have actually armed once;
        # before link is established, keep motors/claw zeroed without stepping arms.
        if armed:
            _stop_all()
            servos.timing_proc()
        else:
            _stop_motors_and_claw()

    time.sleep_ms(10)