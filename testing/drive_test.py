# TODO: Implement
import sys
import time

sys.path.append('./devices')

from EncoderMotor import MotorDriver, EncoderMotor, PID
from Drive import Drive

MOTOR_DRIVER_STBY = 3

PWM_GATE_A = 2
PWM_IN_1A = 1
PWM_IN_2A = 0
ENC_1A = 4
ENC_1B = 5

PWM_GATE_B = 15
PWM_IN_1B = 16
PWM_IN_2B = 17
ENC_2A = 18
ENC_2B = 19

driver = MotorDriver(MOTOR_DRIVER_STBY)
motor_l = EncoderMotor(PWM_GATE_A, PWM_IN_1A, PWM_IN_2A, ENC_1A, ENC_1B)
motor_r = EncoderMotor(PWM_GATE_B, PWM_IN_1B, PWM_IN_2B, ENC_2A, ENC_2B, reverse=True)

drive = Drive(40.0, motor_l, motor_r)

if __name__ == "__main__":
    drive.drive(500, -500)
    time.sleep(2)
    drive.stop()
