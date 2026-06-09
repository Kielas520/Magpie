import serial
import struct
import threading
import time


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

    def close(self):
        with self.lock:
            if self.ser is not None:
                try:
                    self.ser.close()
                except Exception:
                    pass
                self.ser = None

    def __del__(self):
        self.close()

    def _write_fc16(self, register, values):
        """Write multiple holding registers (FC16)"""
        count = len(values)
        msg = bytes([self.slave_address, 0x10,
                     (register >> 8) & 0xFF, register & 0xFF,
                     (count >> 8) & 0xFF, count & 0xFF,
                     count * 2])
        for v in values:
            msg += bytes([(v >> 8) & 0xFF, v & 0xFF])
        crc = _crc16(msg)
        self.ser.write(msg + bytes([crc & 0xFF, (crc >> 8) & 0xFF]))
        time.sleep(0.15)
        self.ser.read(8)

    def _read_fc3(self, register, count=1):
        """Read holding registers (FC3)"""
        msg = bytes([self.slave_address, 0x03,
                     (register >> 8) & 0xFF, register & 0xFF,
                     (count >> 8) & 0xFF, count & 0xFF])
        crc = _crc16(msg)
        self.ser.write(msg + bytes([crc & 0xFF, (crc >> 8) & 0xFF]))
        time.sleep(0.15)
        resp = self.ser.read(5 + count * 2)
        if len(resp) >= 5:
            return [((resp[3 + i * 2] << 8) | resp[4 + i * 2])
                    for i in range((len(resp) - 5) // 2 + 1)]
        return None

    def _build_command(self, rACT, rGTO, rATR, position, speed, force):
        """Build 3-register command per official Robotiq protocol"""
        byte0 = rACT + (rGTO << 3) + (rATR << 4)
        byte1 = 0
        byte2 = 0
        byte3 = max(0, min(255, int(position)))
        byte4 = max(0, min(255, int(speed)))
        byte5 = max(0, min(255, int(force)))
        reg0 = (byte0 << 8) | byte1
        reg1 = (byte2 << 8) | byte3
        reg2 = (byte4 << 8) | byte5
        return [reg0, reg1, reg2]

    def _parse_status(self, registers):
        """Parse 3 registers into status dict per official Robotiq protocol"""
        if not registers or len(registers) < 3:
            return None
        status = {}
        byte0 = (registers[0] >> 8) & 0xFF
        byte1 = registers[0] & 0xFF
        byte2 = (registers[1] >> 8) & 0xFF
        byte3 = registers[1] & 0xFF
        byte4 = (registers[2] >> 8) & 0xFF
        byte5 = registers[2] & 0xFF

        status['gACT'] = (byte0 >> 0) & 0x01
        status['gGTO'] = (byte0 >> 3) & 0x01
        status['gSTA'] = (byte0 >> 4) & 0x03
        status['gOBJ'] = (byte0 >> 6) & 0x03
        status['gFLT'] = byte2
        status['gPR'] = byte3
        status['gPO'] = byte4
        status['gCU'] = byte5
        return status

    def activate(self):
        """Activate gripper (rACT=1, rGTO=0)"""
        with self.lock:
            self._open()
            cmd = self._build_command(1, 0, 0, 0, 0, 0)
            self._write_fc16(0x03E8, cmd)

    def deactivate(self):
        """Deactivate gripper (rACT=0) — clears faults"""
        with self.lock:
            self._open()
            cmd = self._build_command(0, 0, 0, 0, 0, 0)
            self._write_fc16(0x03E8, cmd)

    def is_activated(self):
        """Return True if gripper is operational (gSTA==2, gACT==1, gFLT==0)"""
        st = self.get_status()
        if st is None:
            return False
        return st['gACT'] == 1 and st['gSTA'] in (2, 3) and st['gFLT'] == 0

    def goto(self, position, speed=128, force=128):
        """Activate and go to position"""
        with self.lock:
            self._open()
            cmd = self._build_command(1, 1, 0, position, speed, force)
            self._write_fc16(0x03E8, cmd)

    def grip(self, position=255, speed=128, force=128):
        self.goto(position, speed, force)

    def release(self, speed=128, force=128):
        self.goto(0, speed, force)

    def get_status(self):
        """Read and parse gripper status"""
        with self.lock:
            self._open()
            regs = self._read_fc3(0x07D0, 3)
            return self._parse_status(regs)
