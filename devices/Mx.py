from machine import Pin, I2C

class TCA9548A():
    def __init__(self, i2c_id=0, scl_pin=None, sda_pin=None):
        """
        Initialises a TCA9548A multiplexer with the given I2C ID (defaults to 0).
        """
        self.address = 0x70
        
        self.i2c = I2C(i2c_id, scl=Pin(scl_pin), sda=Pin(sda_pin))
    
    def get_i2c(self):
        return self.i2c
    
    def scan_channel(self, channel):
        self.i2c.writeto(self.address, bytes([1 << channel]))
        devices = []
        devices.append([hex(addr) for addr in i2c.scan()])
        
        devices.remove(self.address)
        
        return devices
    
    def select_channel(self, channel):
        self.i2c.writeto(self.address, bytes([1 << channel]))
    
        