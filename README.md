# Overview
A repository for all code for group A1 in Engineering Project 2 at the University of York.
This project works with our custom-designed robot to complete the IEEE Micromouse Challenge. The robot will flood-fill the maze, and then solve the maze as quickly as possible.

# Contributors
- Luna Brooker
- Eddie Spencer

# Instructions
Upload all files (except `maze_mapping/tests`) to a Pi Pico 2W Board with [MicroPython 1.29.x](https://micropython.org/download/RPI_PICO2_W/) pre-installed. Replace any files and folders currently on the device. The code in `main.py` will run automatically.

# Dependencies
- 1x Pi Pico 2W Board with [MicroPython 1.29.x](https://micropython.org/download/RPI_PICO2_W/) installed.
- 2x Micro Metal Gear Motor with Encoder
- 1 Motor Driver

# Optional
- 1x ICM20948 Inertial Measurement Unit (IMU)
- Up to 3x VL53L4CD Time-Of-Flight Sensor (TOF)

# Credits
- [ICM 20948 MicroPython Library by dobodu](https://github.com/dobodu/ICM20948_DMP_Micropython/tree/main)
- [MicroPython Port of Adafruit i2c_device Library by bvngee](https://github.com/AHSPC/adafruit_i2c_device_micropython)
- [VL53L4CD MicroPython Library by bvngee](https://github.com/AHSPC/VL53L4CD_micropython/tree/main)
- [Simple Enum Implementation in MicroPython by snorklerjoe](https://gist.github.com/snorklerjoe/6f0524de1d6e790f12515e0ed5ad09b9)