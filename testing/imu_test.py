import time
import sys

sys.path.append("./devices")

from Mx import TCA9548A
from IMU import IMU

# --- Devices ---
MX_PIN_SCL = 21
MX_PIN_SDA = 20

IMU_CHANNEL = 3

mux = TCA9548A(i2c_id=0, scl_pin=MX_PIN_SCL, sda_pin=MX_PIN_SDA)

imu = IMU(mux, IMU_CHANNEL)

if __name__ == "__main__":
    time.sleep(4)
    imu.calibrate()
    imu.initialise_and_tare()
    time.sleep(3)
    
    while True:
        imu.get_tared_heading()