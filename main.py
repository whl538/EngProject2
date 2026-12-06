from time import sleep_ms
import sys
import os

sys.path.append('/devices')
sys.path.append('/maze_mapping')

from EncoderMotor import MotorDriver, EncoderMotor, PID
from IMU import IMU
from Mx import TCA9548A
from TOF import TOF
from Drive import Drive

from maze import Cell, Maze, Status
from graph import Graph

from nav import Navigation, Orientation

# --- Device Pins ---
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

MX_PIN_SCL = 21
MX_PIN_SDA = 20

IMU_CHANNEL = 3

TOF_R_CHANNEL = 0
TOF_C_CHANNEL = 1
TOF_L_CHANNEL = 2

# --- PID Constants ---
KP = 1.0
KI = 0.0
KD = 0.0

KP_TURN = 1.0
KI_TURN = 0.0
KD_TURN = 0.0

KP_TOF = 1.0
KI_TOF = 0.0
KD_TOF = 0.0

# --- Navigation Info ---
WHEEL_DIAMETER = 40.0
GRAPH_SAVE_LOCATION = ('/maze_mapping/graph.json')
PATH_SAVE_LOCATION = ('/maze_mapping/path.json')

def init_devices():
    driver = MotorDriver(MOTOR_DRIVER_STBY)
    motor_l = EncoderMotor(PWM_GATE_A, PWM_IN_1A, PWM_IN_2A, ENC_1A, ENC_1B)
    motor_r = EncoderMotor(PWM_GATE_B, PWM_IN_1B, PWM_IN_2B, ENC_2A, ENC_2B, reverse=True)
    
    mux = TCA9548A(i2c_id=0, scl_pin=MX_PIN_SCL, sda_pin=MX_PIN_SDA)
    
    imu = IMU(mux, IMU_CHANNEL)
    
    imu.initialise_and_tare()
    
    tof_r = TOF(mux, TOF_R_CHANNEL)
    tof_c = TOF(mux, TOF_C_CHANNEL)
    tof_l = TOF(mux, TOF_L_CHANNEL)
    
    drive = Drive(WHEEL_DIAMETER, motor_l, motor_r, imu, tof_l, tof_c, tof_r)
    
    drive.init_pid(KP, KI, KD)
    drive.init_pid_turn(KP_TURN, KI_TURN, KD_TURN)
    drive.init_pid_tof(KP_TOF, KI_TOF, KD_TOF)
    
    drive.tare_encoders()
    
    return drive

if __name__ == "__main__":
    
    #sleep_ms(2000)
    drive = init_devices()
    #drive.pid_drive_to_target(drive.mm_to_ticks(200))
    while True:
        print(drive)