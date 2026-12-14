from machine import I2C
import struct
from time import sleep_ms
import math

from Mx import TCA9548A

FILTER_WINDOW = 5

# Pimoroni LSM303D default I2C address is 0x1D (0x1E if address jumper/trace is cut)
ADDR = 0x1D

# Register addresses
WHO_AM_I   = 0x0F  # Expected device ID: 0x49
CTRL1      = 0x20  # Accelerometer data rate & axis enable
CTRL2      = 0x21  # Accelerometer full-scale range
CTRL5      = 0x24  # Magnetometer resolution & data rate
CTRL6      = 0x25  # Magnetometer full-scale range
CTRL7      = 0x26  # Magnetometer power mode
OUT_X_L_M  = 0x08  # Magnetometer data start (6 bytes)
OUT_X_L_A  = 0x28  # Accelerometer data start (6 bytes)

class LSM303D():
    def __init__(self, mux: TCA9548A, channel,
                 offset_x=0.00, offset_y=0.00, offset_z=0.00,
                 scale_x=1.0000, scale_y=1.0000,
                 deadzone=2.0):
        """
        Initialises the IMU on the given multiplexer channel.
        
        Optional parameter for a deadzone (defaults to 2.0).
        """
        self.mux = mux
        self.channel = channel
        self.i2c = None
        
        self.heading_offset = 0.0
        
        self.mux.select_channel(channel)
        self._init_imu()
        
        self.deadzone = deadzone
        
        # --- Filter Tuning Constants ---
        self.alpha = 0.40  # Smoothing factor (0.01 to 1.0). Lower = smoother, but adds tiny lag.

        # --- Filter Memory Buffers ---
        self.filtered_mx = None
        self.filtered_my = None
        
        # --- Measured Parameters ---
        self.heading_buffer = []
        self.heading_offset = 0.0  # Taring offset
        self.previous_heading = 0.0
        
        # --- Hard Iron Offsets ---
        self.offset_x = offset_x
        self.offset_y = offset_y
        self.offset_z = offset_z

        # --- Soft Iron Scaling ---
        self.scale_x = scale_x
        self.scale_y = scale_y
        
    def _init_imu(self):
        """
        Helper function to handle i2c operations when initialising an IMU.
        """
        # Initialise the IMU
        self.i2c = self.mux.get_i2c()
        
        # Verify sensor connection
        chip_id = self.i2c.readfrom_mem(ADDR, WHO_AM_I, 1)[0]
        if chip_id != 0x49:
            raise RuntimeError(f"Unexpected WHO_AM_I: 0x{chip_id:02X} (expected 0x49)")
        
        # Wake up & configure LSM303D
        self.i2c.writeto_mem(ADDR, CTRL1, b'\x57')  # Accel: 50 Hz, X/Y/Z enabled
        self.i2c.writeto_mem(ADDR, CTRL2, b'\x00')  # Accel scale: +/- 2g (0.061 mg/LSB)
        self.i2c.writeto_mem(ADDR, CTRL5, b'\x64')  # Mag: high resolution, 6.25 Hz
        self.i2c.writeto_mem(ADDR, CTRL6, b'\x20')  # Mag scale: +/- 4 gauss (0.160 mgauss/LSB)
        self.i2c.writeto_mem(ADDR, CTRL7, b'\x00')  # Mag: continuous-conversion mode
        
    def read_accel(self):
        """
        Reads and returns the data from the Accelerometer.
        """
        self.mux.select_channel(self.channel)
        raw = self.i2c.readfrom_mem(ADDR, OUT_X_L_A | 0x80, 6)
        x, y, z = struct.unpack('<hhh', raw)
        
        # Convert to g (+/- 2g range -> 0.000061)
        return (x * 0.000061, y * 0.000061, z * 0.000061)
    
    def read_mag(self):
        """
        Reads and returns the data from the Magnetometer.
        """
        self.mux.select_channel(self.channel)
        raw = self.i2c.readfrom_mem(ADDR, OUT_X_L_M | 0x80, 6)
        x, y, z = struct.unpack('<hhh', raw)
    
        # Convert to gauss (+/- 4 gauss range -> 0.000160 gauss)
        return (x * 0.000160, y * 0.000160, z * 0.000160)
    
    def read_raw_sensor_data(self):
        """
        Reads and returns the raw sensor data from the Accelerometer and Magnetometer.
        
        Returns ax, ay, az, mx, my, mz.
        """
        ax, ay, az = self.read_accel()
        mx, my, mz = self.read_mag()
        
        mx = (mx - self.offset_x) * self.scale_x
        my = (my - self.offset_y) * self.scale_y
        mz = mz - self.offset_z
        
        my = -my
        mz = -mz
        
        # Exponential Moving-Average Low Pass Filter
        if self.filtered_mx is None:
            # Seed the filter on the very first frame
            self.filtered_mx = mx
            self.filtered_my = my
        else:
            # Smooth out spikes: New value weighs 15%, old history retains 85%
            self.filtered_mx = (self.alpha * mx) + ((1.0 - self.alpha) * self.filtered_mx)
            self.filtered_my = (self.alpha * my) + ((1.0 - self.alpha) * self.filtered_my)
        
        return ax, ay, az, self.filtered_mx, self.filtered_my, mz
    
    def calculate_tilt_compensated_heading(self):
        """
        Reads the sensor and calculates a raw tilt-compensated heading (0 to 360).
        """
        self.mux.select_channel(self.channel)
        ax, ay, az, mx, my, mz = self.read_raw_sensor_data()
        
        # Calculate Roll and Pitch from Accelerometer
        roll = math.atan2(ay, az)
        pitch = math.atan2(-ax, math.sqrt(ay * ay + az * az))
        
        # Tilt-compensate Magnetometer readings
        mx_comp = mx * math.cos(pitch) + mz * math.sin(pitch)
        my_comp = (mx * math.sin(roll) * math.sin(pitch) +
                   my * math.cos(roll) -
                   mz * math.sin(roll) * math.cos(pitch))
        
        # Calculate heading in degrees
        raw_heading = math.degrees(math.atan2(my_comp, mx_comp))
        
        if raw_heading < 0:
            raw_heading += 360.0
            
        return raw_heading
    
    def get_smoothed_heading(self, new_raw_heading):
        """
        Applies a rolling vector average to eliminate noise and handle 359°/0° wrapping.
        """
        # Convert incoming angle to radians
        rad = math.radians(new_raw_heading)
        self.heading_buffer.append(rad)

        if len(self.heading_buffer) > FILTER_WINDOW:
            self.heading_buffer.pop(0)

        # Sum up the vector components of all saved samples
        sum_sin = sum(math.sin(r) for r in self.heading_buffer)
        sum_cos = sum(math.cos(r) for r in self.heading_buffer)

        # Convert the averaged vector components back into degrees
        smoothed_angle = math.degrees(math.atan2(sum_sin, sum_cos))

        if smoothed_angle < 0:
            smoothed_angle += 360.0

        return smoothed_angle
    
    def initialise_and_tare(self):
        """
        Stabilises the sensor reading at startup and saves the current angle as 0°.
        """
        print("Initialising sensor... Keep it completely still.")
        
        self.mux.select_channel(self.channel)
        
        # Find a stable baseline
        total_samples = 20
        for _ in range(total_samples):
            raw = self.calculate_tilt_compensated_heading()
            stable_raw = self.get_smoothed_heading(raw)
            sleep_ms(100)

        self.heading_offset = stable_raw
        print(f"Sensor Tared! Baseline offset stored: {self.heading_offset:.2f}°\n")
        
    def calibrate(self, stop_button):
        """
        Calibrate the Hard Iron Offsets and Soft Iron Scaling.
        Parameter for a button object used to stop the calibration
        """
        # Initialise variables ready for calibration
        x_max = -999999
        x_min = 999999
        y_max = -999999
        y_min = 999999

        print("Beginning calibration. Slowly turn robot in 360 degree circle then press button...")

        while True:
            if not stop_button.value():
                print(f"X_MAX = {x_max:.2f}\nX_MIN = {x_min:.2f}\nY_MAX = {y_max:.2f}\nY_MIN = {y_min:.2f}\n")
                print("")
                offset_x = (x_max + x_min) / 2
                offset_y = (y_max + y_min) / 2
                dX = x_max - x_min
                dY = y_max - y_min
                print(f"dX = {dX:.4f}\ndY = {dY:.4f}")
                print("")
                avg = (dX + dY) / 2
                print(f"AVG = {avg:.4f}")
                print("")
                print("--- Constant Values ---")
                print(f"OFFSET_X: {offset_x}\nOFFSET_Y: {offset_y}")
                print(f"SCALE_X: {avg/dX:.4f}\nSCALE_Y: {avg/dY:.4f}")
                print("------------")

                self.offset_x = offset_x
                self.offset_y = offset_y
                self.scale_x = avg/dX
                self.scale_y = avg/dY
                sleep_ms(500)
                break

            try:
                mx, my, mz = self.read_mag()
                x_max = max(x_max, mx)
                x_min = min(x_min, mx)
                y_max = max(y_max, my)
                y_min = min(y_min, my)
                sleep_ms(20)
            except Exception as e:
                print(e)
    
    def get_tared_heading(self):
        """
        Returns a Tared and Adjusted heading with all offsets applied.
        """
        # Get raw heading
        raw_heading = self.calculate_tilt_compensated_heading()

        relative_heading = raw_heading - self.heading_offset

        relative_heading %= 360.0


        # Smooth out readings
        smooth_tared_heading = self.get_smoothed_heading(relative_heading)

        # Apply deadzone
        diff = abs(smooth_tared_heading - self.previous_heading)
        if diff > 180:
            diff = 360 - diff

        if diff >= self.deadzone:
            self.previous_heading = smooth_tared_heading
            print(f"Stable Tared Heading: {smooth_tared_heading}°")

        return self.previous_heading  # Return previous_heading, since it will be updated if appropriate.