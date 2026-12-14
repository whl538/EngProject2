import math
from time import sleep_ms

from lsm import LSM303D
from TOF import TOF
from EncoderMotor import EncoderMotor, PID

SLEEP_BETWEEN_ACTIONS = 1000  # How long to sleep between actions, in ms. Start high when testing.

class Drive():
    def __init__(self, wheel_diameter,
                 left_motor: EncoderMotor, right_motor: EncoderMotor,
                 imu: LSM303D | None = None,
                 tof_left: TOF | None = None, tof_centre: TOF | None = None, tof_right: TOF | None = None):
        """
        Initialises a Drive object.

        Required Parameters:
          `wheel_diameter` (float): The diameter of the wheels in mm.
          `left_motor` (EncoderMotor): The EncoderMotor located on the drive's left side.
          `right_motor` (EncoderMotor): The EncoderMotor located on the drive's right side.
        
        Optional Parameters:
          `imu` (IMU): The IMU object (Default=None).
          `tof_left` (TOF): The Time-Of-Flight sensor on the left of the drive (Default=None).
          `tof_centre` (TOF): The Time-Of-Flight sensor on the center of the drive (Default=None).
          `tof_right` (TOF): The Time-Of-Flight sensor on the right of the drive (Default=None).
        """
        self.wheel_diameter = wheel_diameter
        
        # Initialise motors
        self.left_motor = left_motor
        self.right_motor = right_motor
        
        # Initialise sensors
        self.imu = imu
        self.tof_left = tof_left
        self.tof_centre = tof_centre
        self.tof_right = tof_right
        
        # Stored PID values (default to 0 until set up manually)
        (self.kp, self.ki, self.kd) = (1.0, 0.0, 0.0)
        
        (self.kp_turn, self.ki_turn, self.kd_turn) = (1.0, 0.0, 0.0)
        
        self.kp_tof = 1.0
        self.ki_tof = 0.0
        self.kd_tof = 0.0
        
        # Store integral and prev_error for tof movement. Allows function to be non-blocking.
        self.integral_tof = 0
        self.prev_error_tof = 0
        
        self.pid_left = None
        self.pid_right = None
        
    # --- PID Methods ---    
    def init_pid(self, kp, ki, kd, max_speed=800):
        """
        Initialises PID control (for straight encoder movements) with the given constants.
        """
        (self.kp, self.ki, self.kd) = (kp, ki, kd)
        self.pid_left = PID(self.left_motor, kp, ki, kd, uMaxIn=max_speed)
        self.pid_right = PID(self.right_motor, kp, ki, kd, uMaxIn=max_speed)
        
    def init_pid_turn(self, kp, ki, kd):
        """
        Initialises PID control (for turning) with the given constants.
        """
        (self.kp_turn, self.ki_turn, self.kd_turn) = (kp, ki, kd)
    
    def init_pid_tof(self, kp, ki, kd):
        """
        Initialises PID control (for turning) with the given constants.
        """
        self.kp_tof = kp
        self.ki_tof = ki
        self.kd_tof = kd
    
    def disable_pid(self):
        """
        Disables Encoder PID control.
        """
        self.pid_left = None
        self.pid_right = None
        
    # --- Utility Methods ---
    def get_wheel_diameter(self):
        """
        Returns the wheel diameter in mm.
        """
        return self.wheel_diameter
    
    def ticks_to_mm(self, ticks):
        """
        Converts encoder ticks to mm.
        """
        total_rotations = ticks / self.left_motor.get_counts_per_rotation()
        mm_per_rotation = self.wheel_diameter * math.pi
        
        return total_rotations * mm_per_rotation
    
    def mm_to_ticks(self, mm):
        """
        Converts mm to encoder ticks.
        """
        mm_per_rotation = self.wheel_diameter * math.pi
        total_rotations = mm / mm_per_rotation
        
        return total_rotations * self.left_motor.get_counts_per_rotation()
    
    # --- Decision Methods ---
    def turn_left(self, target_angle):
        """
        Decides whether the robot should turn left.
        Returns True if should turn left, False otherwise.
        Used for deciding the quickest way to a target angle.
        """
        curr_angle = self.imu.get_tared_heading()
        
        l = (curr_angle + (360 - target_angle)) % 360
        r = (target_angle - curr_angle) % 360
        
        return min(l, r) == l
    
    # --- Sensor Data ---
    def reset_encoders(self):
        """
        Tares both motor encoders.
        """
        self.left_motor.tare_encoder()
        self.right_motor.tare_encoder()
        
    def read_encoders(self):
        """
        Reads both motor encoders.
        """
        return (self.left_motor.get_position(), self.right_motor.get_position())
    
    def read_imu(self):
        """
        Reads the value of the IMU.
        """
        return self.imu.get_tared_heading()
    
    def read_tofs(self):
        """
        Reads the value of the TOF sensors.
        """
        return (self.tof_left.get_reading(), self.tof_centre.get_reading(), self.tof_right.get_reading())
    
    # --- Movement Methods (Closed-Loop Speed Control) ---
    def drive(self, l_speed, r_speed):
        """
        Drives the robot using closed-loop speed control.
        """
        self.pid_left.set_speed(l_speed)
        self.pid_right.set_speed(r_speed)
    
    def straight(self, speed):
        """
        Drives the robot in a straight line using closed-loop speed control.
        """
        self.drive(speed, speed)
    
    def turn(self, speed):
        """
        Turns the robot on-the-spot using closed-loop speed control (a positive speed is a right turn).
        """
        self.drive(speed, -speed)
    
    def stop(self):
        """
        Stops the robot.
        """
        self.left_motor.spin(0)
        self.right_motor.spin(0)
    
    # --- Movement (Closed-Loop Position Control) ---
    def pid_drive_to_target(self, target, threshold):
        """
        Drives in a straight line to a target point. Takes the target in encoder ticks.
        """
        l_encoder, _ = self.read_encoders()
        while (abs(math.floor(target) - l_encoder) > threshold):
            l_encoder, _ = self.read_encoders()
            self.pid_left.set_target(target)
            self.pid_right.set_target(target)
            
        sleep_ms(SLEEP_BETWEEN_ACTIONS)
    
    def pid_turn_left(self, target, max_speed, break_threshold):
        """
        Turns left to a target angle using PID control. Takes the target in deg.
        Also takes a break threshold (in encoder counts) to prevent infinite loops due to calibration errors.
        """
        integral = 0
        prev_error = target
        imu_value = self.imu.get_tared_heading()
        
        target = 360 - target  # Accounting for wraparound in IMU measurement
        
        scale_factor = 1000/target
        
        while (imu_value > target + break_threshold) or (imu_value < target - break_threshold) or (self.left_motor.get_speed() != 0) or (self.right_motor.get_speed() != 0):
            error = target - imu_value
            derivative = error - prev_error
            prev_error = error
            if abs(error) > 7 or error == 0:
                integral = 0
            else:
                integral += error
            
            speed = error * self.kp_turn + integral * self.ki_turn + derivative * self.kd_turn
            adj_speed = speed * scale_factor
            out_speed = int(min(adj_speed, max_speed))
            
            self.left_motor.spin(-out_speed)
            self.right_motor.spin(out_speed)
            
        sleep_ms(SLEEP_BETWEEN_ACTIONS)
    
    def pid_turn_right(self, target, max_speed, break_threshold):
        """
        Turns right to a target angle using PID control. Takes the target in deg.
        Also takes a break threshold (in encoder counts) to prevent infinite loops due to calibration errors.
        """
        integral = 0
        prev_error = target
        imu_value = self.imu.get_tared_heading()
        
        scale_factor = 1000/target
        
        while (imu_value > target + break_threshold) or (imu_value < target - break_threshold) or (self.left_motor.get_speed() != 0) or (self.right_motor.get_speed() != 0):
            error = target - imu_value
            derivative = error - prev_error
            prev_error = error
            if abs(error) > 7 or error == 0:
                integral = 0
            else:
                integral += error
            
            speed = error * self.kp_turn + integral * self.ki_turn + derivative * self.kd_turn
            adj_speed = speed * scale_factor
            out_speed = int(min(adj_speed, max_speed))
            
            self.left_motor.spin(out_speed)
            self.right_motor.spin(-out_speed)
            
        sleep_ms(SLEEP_BETWEEN_ACTIONS)
    
    def pid_turn(self, target, max_speed, break_threshold):
        """
        Turns to a target angle using PID control. Takes the target in deg.
        Automatically decides which way is best to turn based on distance to the target angle.
        Also takes a break threshold (in encoder counts) to prevent infinite loops due to calibration errors.
        """
        if self.turn_left(target):
            self.pid_turn_left(target, max_speed, break_threshold)
        else:
            self.pid_turn_right(target, max_speed, break_threshold)
            
    def pid_tof(self, max_speed, threshold):
        """
        Drives forward until the centre time-of-flight sensor detects a wall within its threshold.
        Uses PID control to stop the robot hitting the wall. Also takes a max speed to travel when
        wall is outside of tof's max range.
        """
        if self.prev_error_tof == 0:
            self.prev_error_tof = self.tof_centre.get_reading()
            
        error = self.tof_centre.get_reading() - threshold
        
        if self.tof_centre.get_reading() > threshold:
            error = self.tof_centre.get_reading() - threshold
            derivative = error - self.prev_error_tof
            self.prev_error_tof = error
            
            if abs(error) > 25 or error == 0:
                self.integral_tof = 0
            else:
                self.integral_tof += error
                
            scale_factor = 1000/300
            
            pid_speed = error * self.kp_tof + self.integral_tof * self.ki_tof + derivative * self.kd_tof
            pid_adjusted_speed = pid_speed * scale_factor  # Convert pid speed to same scale as max speed
            output_speed = int(min(pid_adjusted_speed, max_speed))
            
            if output_speed < 50:
                break
            
            self.left_motor.spin(output_speed)
            self.right_motor.spin(output_speed)
    
    def __str__(self):
        """
        String representation of the Drive object.
        """
        motor_info =  f"Left Motor: {str(self.left_motor)}\nRight Motor: {str(self.right_motor)}\n"

        if self.imu:
            imu_info = f"Current Heading: {self.imu.get_tared_heading()}\n"
        else:
            imu_info = "No IMU in-use.\n"

        tof_info = "Time-Of-Flight Readings:\n"

        if self.tof_left:
            tof_info_l = f"\tLeft: {self.tof_left.get_reading()}\n"
        else:
            tof_info_l = "\tNo Left TOF\n"

        if self.tof_centre:
            tof_info_c = f"\tCentre: {self.tof_centre.get_reading()}\n"
        else:
            tof_info_c = "\tNo Centre TOF\n"

        if self.tof_right:
            tof_info_r = f"\tRight: {self.tof_right.get_reading()}\n"
        else:
            tof_info_r = "\tNo Right TOF\n"
        
        return motor_info + imu_info + tof_info + tof_info_l + tof_info_c + tof_info_r