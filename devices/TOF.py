import sys

sys.path.append('../lib')

from machine import I2C
from Mx import TCA9548A
from vl53l4cd import VL53L4CD


class TOF():
    def __init__(self, mux: TCA9548A, channel,
                 timing=50, inter=0):
        """
        Initialises the TOF on the given multiplexer channel.

        Optional parameters for timing budget (must be between 10ms and 200ms -
        lower is faster but more noisy) (defaults to 50ms), and inter-measurement period,
        which must be greater than or equal to the timing budget (defaults to 0, which indicates
        continuous mode).

        Raises a ValueError if these parameters are given but are not within range.
        """
        self.mux = mux
        self.channel = channel
        self.tof = None
        
        self.mux.select_channel(channel)
        self._init_tof(timing, inter)
        
    def _init_tof(self, timing=50, inter=0):
        """
        Helper function to handle i2c operations when initialising a TOF sensor.
        """
        self.tof = VL53L4CD(self.mux.get_i2c())
        
        if (timing < 10) or (timing > 200):
            raise ValueError(f"Timing is set to {timing}. Please ensure it is between 10ms and 200ms!")
        else:
            self.tof.timing_budget = timing
        
        if inter < timing and inter != 0:
            raise ValueError("Inter must either be 0 or greater than/equal to timing!")
        else:
            self.tof.inter_measurement = inter
        
        self.tof.start_ranging()
    
    def get_reading(self):
        """
        Gets TOF sensor reading in mm
        """
        self.mux.select_channel(self.channel)
        distance = self.tof.get_distance()
        distance *= 10
        
        return distance
    
