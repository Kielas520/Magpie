import serial
import threading
import time


REG_POSITION = 0x03E8
REG_SPEED = 0x03E9
REG_FORCE = 0x03EA
REG_COMMAND = 0x03EB

REG_STATUS = 0x07D0
REG_POSITION_ACTUAL = 0x07D1
REG_CURRENT = 0x07D2

CTRL_ACTIVATE_GO = 0x03


def _crc16(data):
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            if crc & 1:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc


class Robotiq2F140Agent:
    def __init__(self, serial_port, baudrate=115200, slave_address=9):
        self.serial_port = serial_port
        self.baudrate = baudrate
        self.slave_address = slave_address
        self.lock = threading.Lock()
        self.ser = None

    def _open(self):
        if self.ser is None:
            self.ser = serial.Serial(
                port=self.serial_port,
                baudrate=self.baudrate,
                bytesize=8,
                parity='N',
                stopbits=1,
                timeout=1,
            )

    def _write_multiple_registers(self, start_reg, values):
        count = len(values)
        byte_count = count * 2
        msg = bytes([self.slave_address, 0x10,
                     (start_reg >> 8) & 0xFF, start_reg & 0xFF,
                     (count >> 8) & 0xFF, count & 0xFF,
                     byte_count])
        for v in values:
            msg += bytes([(v >> 8) & 0xFF, v & 0xFF])
        crc = _crc16(msg)
        frame = msg + bytes([crc & 0xFF, (crc >> 8) & 0xFF])
        self.ser.write(frame)
        time.sleep(0.15)
        self.ser.read(8)

    def _read_input_register(self, reg):
        msg = bytes([self.slave_address, 0x04,
                     (reg >> 8) & 0xFF, reg & 0xFF,
                     0x00, 0x01])
        crc = _crc16(msg)
        self.ser.write(msg + bytes([crc & 0xFF, (crc >> 8) & 0xFF]))
        time.sleep(0.1)
        resp = self.ser.read(7)
        if len(resp) >= 5 and resp[1] == 0x04:
            return (resp[3] << 8) | resp[4]
        return None

    def goto(self, position, speed=128, force=128):
        position = max(0, min(255, int(position)))
        speed = max(0, min(255, int(speed)))
        force = max(0, min(255, int(force)))

        with self.lock:
            self._open()
            self._write_multiple_registers(REG_POSITION,
                                           [position, speed, force, CTRL_ACTIVATE_GO])

    def grip(self, position=255, speed=128, force=128):
        self.goto(position, speed, force)

    def release(self, speed=128, force=128):
        self.goto(0, speed, force)
