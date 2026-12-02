import time
import sys

sys.path.append("./devices")

from Mx import TCA9548A
from TOF import TOF

# --- Devices ---
MX_PIN_SCL = 21
MX_PIN_SDA = 20

TOF_R_CHANNEL = 0
TOF_C_CHANNEL = 1
TOF_L_CHANNEL = 2

mux = TCA9548A(i2c_id=0, scl_pin=MX_PIN_SCL, sda_pin=MX_PIN_SDA)

tof_r = TOF(mux, TOF_R_CHANNEL)
tof_c = TOF(mux, TOF_C_CHANNEL)
tof_l = TOF(mux, TOF_L_CHANNEL)

if __name__ == "__main__":
    while True:
        print(f"TOF Readings: \n\tLeft: {tof_l.get_reading()} \n\tCentre: {tof_c.get_reading()} \n\tRight: {tof_r.get_reading()}")