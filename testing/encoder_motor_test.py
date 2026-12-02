# CONFIRMED WORKING

import sys
import time

sys.path.append('./devices')

from EncoderMotor import EncoderMotor, MotorDriver

driver = MotorDriver(3)

motor = EncoderMotor(2, 1, 0, 11, 10)

if __name__ == "__main__":
    while True:
        motor.spin(500)
        print(motor.get_position())
        
        time.sleep(0.5)
        