import minimalmodbus
import serial
import threading


POSITION_HIGH_8 = 0x0102
POSITION_LOW_8 = 0x0103
SPEED = 0x0104
FORCE = 0x0105
MOTION_TRIGGER = 0x0108


class ChangingTekClawAgent:
    def __init__(self, serial_port, baudrate=115200):
        ser = serial.Serial(
            port=serial_port,
            baudrate=baudrate,
            bytesize=8,
            parity='N',
            stopbits=1,
            timeout=1,
        )
        minimalmodbus._serialports[serial_port] = ser

        self.instrument = minimalmodbus.Instrument(serial_port, 1)

        self.lock = threading.Lock()

        self.device_id = 0x01
        self.global_speed = 80
        self.global_force = 100

        self.grip_position = 10000
        self.release_position = 0

    def write_position_high8(self, value):
        with self.lock:
            self.instrument.write_register(POSITION_HIGH_8, value, functioncode=6)

    def write_position_low8(self, value):
        with self.lock:
            self.instrument.write_register(POSITION_LOW_8, value, functioncode=6)

    def write_position(self, value):
        with self.lock:
            self.instrument.write_long(POSITION_HIGH_8, value)

    def write_speed(self, speed):
        with self.lock:
            self.instrument.write_register(SPEED, speed, functioncode=6)

    def write_force(self, force):
        with self.lock:
            self.instrument.write_register(FORCE, force, functioncode=6)

    def trigger_motion(self):
        with self.lock:
            self.instrument.write_register(MOTION_TRIGGER, 1, functioncode=6)

    def grip(self, position=None, speed=None, force=None):
        speed = speed if speed is not None else self.global_speed
        force = force if force is not None else self.global_force
        position = position if position is not None else self.grip_position

        self.write_position(position)
        self.write_speed(speed)
        self.write_force(force)
        self.trigger_motion()

    def release(self, position=None, speed=None, force=None):
        speed = speed if speed is not None else self.global_speed
        force = force if force is not None else self.global_force
        position = position if position is not None else self.release_position

        self.write_position(position)
        self.write_speed(speed)
        self.write_force(force)
        self.trigger_motion()
