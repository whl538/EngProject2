from time import sleep_ms
import sys
import os

from machine import Pin

sys.path.append('/devices')
sys.path.append('/maze_mapping')

from EncoderMotor import MotorDriver, EncoderMotor, PID
from Mx import TCA9548A
from TOF import TOF
from Drive import Drive
from lsm import LSM303D

from maze import Cell, Maze, Status
from graph import Graph

from nav import Navigation, Orientation

# --- Device Pins ---
MOTOR_DRIVER_STBY = 8

PWM_GATE_A = 18
PWM_IN_1A = 16
PWM_IN_2A = 17
ENC_1A = 1
ENC_1B = 0

PWM_GATE_B = 4
PWM_IN_1B = 7
PWM_IN_2B = 6
ENC_2A = 3
ENC_2B = 2

MX_PIN_SCL = 21
MX_PIN_SDA = 20

IMU_CHANNEL = 3

TOF_R_CHANNEL = 1
TOF_C_CHANNEL = 0
TOF_L_CHANNEL = 2

BUTTON_PIN = 19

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

MAX_DRIVE_SPEED = 800

# --- Navigation Info ---
WHEEL_DIAMETER = 40.0
GRAPH_SAVE_LOCATION = ('/maze_mapping/graph.json')
PATH_SAVE_LOCATION = ('/maze_mapping/path.json')

# --- Button --- 
if BUTTON_PIN:
    button = Pin(BUTTON_PIN, Pin.IN)
else:
    button = None

def init_devices():
    driver = MotorDriver(MOTOR_DRIVER_STBY)
    motor_l = EncoderMotor(PWM_GATE_A, PWM_IN_1A, PWM_IN_2A, ENC_1A, ENC_1B, reverse=True)
    motor_r = EncoderMotor(PWM_GATE_B, PWM_IN_1B, PWM_IN_2B, ENC_2A, ENC_2B)
    
    mux = TCA9548A(i2c_id=0, scl_pin=MX_PIN_SCL, sda_pin=MX_PIN_SDA)
    
    imu = LSM303D(mux, IMU_CHANNEL, deadzone=3.0)
    
    imu.initialise_and_tare()
    if button:
        imu.calibrate(button)
        
    sleep_ms(1000)
    
    tof_r = TOF(mux, TOF_R_CHANNEL)
    tof_c = TOF(mux, TOF_C_CHANNEL)
    tof_l = TOF(mux, TOF_L_CHANNEL)
    
    drive = Drive(WHEEL_DIAMETER, motor_l, motor_r, imu, tof_l, tof_c, tof_r)
    
    drive.init_pid(KP, KI, KD, MAX_DRIVE_SPEED)
    drive.init_pid_turn(KP_TURN, KI_TURN, KD_TURN)
    drive.init_pid_tof(KP_TOF, KI_TOF, KD_TOF)
    
    drive.reset_encoders()
    
    return drive

if __name__ == "__main__":
    running = False
    drive = init_devices()
    distance = drive.mm_to_ticks(200)
    
    while True:
        try:
            if button.value():
                running = True
                drive.reset_encoders()
        except:
            print("Button not set up!")
            break
            
        if running:
            drive.pid_drive_to_target(distance)
            # drive.straight(500)
            # sleep_ms(5000)
            drive.stop()
            running = False
            
