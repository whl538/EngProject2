from machine import Pin, PWM, disable_irq, enable_irq

from time import sleep_ms, ticks_us

class MotorDriver():
    def __init__(self, standby_pin):
        """
        Initialises a MotorDriver object.
        
        Required Parameters:
          `standby_pin` (int): Standby pin on the motor driver.
        """
        self.standby = Pin(standby_pin, Pin.OUT)
        self.standby.value(1)

class EncoderMotor():
    
    # Instance variable for keeping track of motor position
    pos = 0
    
    
    def __init__(self, pwm_gate,
                 pwm_in1, pwm_in2,
                 enc_pin2=None, enc_pin1=None,
                 pulse_frequency=50,
                 gear_ratio=20,
                 reverse=False):
        """
        Initialises an EncoderMotor object.
        
        Required Parameters:
          `pwm_gate` (int): PWMA/B pin on the motor driver.
          `pwm_in_1` (int): A/BIN1 pin on the motor driver.
          `pwm_in_2` (int): A/BIN2 pin on the motor driver.
          
        Optional Parameters:
          `enc_pin1` (int): Pin B for encoder (Default=None).
          `enc_pin2` (int): Pin A for encoder (Default=None).
          `pulse_frequency` (int): Frequency of the motor pulse, in Hz (Default=50).
          `gear_ratio` (int): The external gear ratio of the motor (Default=20).
          `reverse` (bool): Whether the direction of rotation is reversed (Default=False).
        """
        self.gear_ratio = gear_ratio
        self.freq = pulse_frequency
        self.speed = 0
        self.reverse = reverse
        
        # Setup motor outputs
        self.pwm_a = Pin(pwm_in1, Pin.OUT)
        self.pwm_b = Pin(pwm_in2, Pin.OUT)
        
        self.pwm_gate = PWM(Pin(pwm_gate, Pin.OUT), pulse_frequency)
        
        if enc_pin1 and enc_pin2:
            self.enc_1 = Pin(enc_pin1, Pin.IN)
            self.enc_2 = Pin(enc_pin2, Pin.IN)
            # Interrupt initialisation
            self.enc_2.irq(trigger=Pin.IRQ_RISING, handler=self.handle_interrupt)
            
        else:
            self.enc_1 = None
            self.enc_2 = None
        
        
        
    # Interrupt handler
    def handle_interrupt(self, pin):
        """
        Handles the interrupt function for encoder.
        """
        a = self.enc_1.value()
        if a > 0:
            self.pos += 1
        else:
            self.pos -= 1
    
    def convert(self, value, i_min, i_max, o_min, o_max):
        """
        Maps a variable range to another.
        
        Required Parameters:
          `value` (int): Value to map.
          `i_min` (int): Lower bound of the value's current range.
          `i_max` (int): Upper bound of the value's current range.
          `o_min` (int): Lower bound of the value's target range.
          `o_max` (int): Upper bound of the value's target range.
        """
        if value < 0:
            value *= -1
        return max(min(o_max, (value - i_min) * (o_max - o_min) // (i_max - i_min) + o_min), o_min)
    
    def spin(self, speed):
        """
        Function for open loop speed control. Spins the motor at the desired speed.
        """
        pwm = self.convert(speed, 0, 1000, 0, 65535)
        self.speed = pwm
        self.pwm_gate.duty_u16(pwm)
        
        if self.reverse:
            speed *= -1
        
        if speed > 0:
            self.pwm_a(1)
            self.pwm_b(0)
        else:
            self.pwm_a(0)
            self.pwm_b(1)
    
    def get_position(self):
        """
        Returns the motor's current encoder value.
        """
        return self.pos
    
    def get_speed(self):
        """
        Returns the motor's current target speed.
        """
        return self.speed
    
    def tare_encoder(self):
        """
        Sets the motor's current encoder value to 0.
        """
        self.pos = 0
    
    def get_counts_per_rotation(self):
        """
        Returns the number of encoder counts per rotation of the motor's output shaft.
        """
        return 3 * self.gear_ratio
    
    def __str__(self):
        return f"Target Speed: {self.speed}. Encoder Value: {self.pos}."

class PID():
    
    # Instance variable for previous position
    previous_pos = 0
    
    def __init__(self, motor: EncoderMotor,
                 kp=1.0, ki=0.0, kd=0.0,
                 uMaxIn=800, eprev=0, eintegral=0):
        """
        Initialises a closed-loop PID object attached to the given motor with the provided constants.
        """
        self.motor = motor
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.sigMaxIn = uMaxIn
        self.eprev = eprev
        self.eintegral = eintegral
        
    def feedback(self, value, target, dT):
        """
        Calculates the feedback signal. Takes current value, target, and change in time.
        """
        # Proportional
        error = target - value
        
        # Integral
        self.eintegral += error*deltaT
        
        # Derivative
        derivative = (error-self.eprev) / deltaT
        
        # Control Signal
        signal = self.kp * error + self.ki * self.eintegral + self.kd * derivative
        
        # Direction and power
        if signal > 0:
            signal = min(signal, self.sigMaxIn)
        else:
            signal = max(signal, -self.sigMaxIn)
        
        self.eprev = error
        return signal
    
    def set_target(self, target):
        """
        Function for closed-loop position control.
        """
        # The loop runs in a constant time, so deltaT is defined.
        deltaT = .01
        adj_target = None
        
        # Disable the interrupt to check encoder value
        state = disable_irq()
        step = self.motor.get_position()
        
        # Re-enable the interrupt
        enable_irq(state)
        
        # Remap step and target to the same scale as the motor speed, otherwise error can start so small we don't move
        scale_factor = 1000 / abs(target)
        adj_target = target * scale_factor
        adj_step = step * scale_factor
            
        # Calculate control signal
        speed = int(self.feedback(adj_step, adj_target, deltaT))
        
        # Set speed
        self.motor.spin(speed)
        print(step, target)  # Print for debugging
        
        # Keep delay constant for deltaT
        sleep_ms(10)
        
    def set_speed(self, speed):
        """
        Function for closed-loop speed control.
        """  
        # Disable the interrupt to check encoder value
        state = disable_irq()
        step = self.motor.get_position()
        
        # Re-enable the interrupt
        enable_irq(state)
        
        # The loop runs in a constant time, so deltaT is defined.
        deltaT = .05
        
        # Current encoder tick rate
        velocity = (step - self.previous_pos) / deltaT
        self.previous_pos = step
        
        # Converted to RPM
        v = velocity/self.motor.get_counts_per_revolution()*60
        
        # Calculate control signal
        x = int(self.feedback(v, velocity, deltaT))
        
        self.motor.spin(x)
        print(v, speed)  # Print for debugging
        
        # Keep delay constant for deltaT
        sleep_ms(50)
        
        