import __main__
import time
import rc_module
from machine import Pin, PWM

rc_module.rc_slave_init()
servos = ServosController()
motors = MotorsController()

CENTER_ADC = 2048
DEADZONE = 250

while True:
    rc_data = rc_module.rc_slave_data()

    if rc_data:

        L1_adc = rc_data[0]

        if L1_adc > 3000:
            motors.set_speed(2, 1024)

        elif L1_adc < 1000:
            motors.set_speed(2, -1024)

        else:
            motors.set_speed(2, 0)

        L3_adc = rc_data[2]
        if L3_adc > (CENTER_ADC + DEADZONE):
            servos.set_angle_stepping(1, 180, 10)

        elif L3_adc < (CENTER_ADC - DEADZONE):
            servos.set_angle_stepping(1, 0, 10)

        else:
            servos.set_angle_step(1, 0)

        R1_adc = rc_data[3]

        if R1_adc > (CENTER_ADC + DEADZONE):
            servos.set_speed(3, 50)

        elif R1_adc < (CENTER_ADC - DEADZONE):
            servos.set_speed(3, -50)

        else:
            servos.set_speed(3, 0)

        R3_adc = rc_data[5]
        if R3_adc > (CENTER_ADC + DEADZONE):
            servos.set_angle_stepping(2, 180, 10)
        elif R3_adc < (CENTER_ADC - DEADZONE):
            servos.set_angle_stepping(2, 0, 10)
        else:
            servos.set_angle_step(2, 0)

        servos.timing_proc()
        time.sleep_ms(10)