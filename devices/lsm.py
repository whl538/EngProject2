from machine import I2C
import struct
import time
import math

from Mx import TCA9548A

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
    def __init__(self, mux: TCA9548A, channel, deadzone=2.0):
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
        
        # --- Measured Parameters ---
        self.previous_heading = 0.0
        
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
        
        my = my
        mz = mz
        
        return ax, ay, az, mx, my, mz
    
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
    
    def initialise_and_tare(self):
        """
        Stabilises the sensor reading at startup and saves the current angle as 0°.
        """
        print("Initialising sensor... Keep it completely still.")
        
        self.mux.select_channel(self.channel)
        
        # Find a stable baseline
        total_samples = 20
        for _ in range(total_samples):
            heading = self.calculate_tilt_compensated_heading()
        
        self.heading_offset = heading
        print(f"Sensor Tared! Baseline offset stored: {self.heading_offset:.2f}°\n")
    
    def get_tared_heading(self):
        """
        Returns a tared and adjusted heading with all offsets applied.
        """
        self.mux.select_channel(self.channel)
        
        raw_heading = self.calculate_tilt_compensated_heading()
        
        relative_heading = raw_heading - self.heading_offset
        
        relative_heading %= 360.0
        
        # Apply deadzone
        diff = abs(relative_heading - self.previous_heading)
        if diff > 180:
            diff = 360 - diff
        
        if diff >= self.deadzone:
            self.previous_heading = relative_heading
            print(f"Stable Tared Heading: {relative_heading}°")
        
        return self.previous_heading  # Return previous_heading, since it will be updated if appropriate.