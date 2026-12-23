"""Small synchronous Modbus RTU master for a single Linux serial line."""

import fcntl
import math
import os
import select
import struct
import termios
import time

READ_LIMITS = {1: 2000, 2: 2000, 3: 125, 4: 125}


def frame(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0xA001 if crc & 1 else 0)
    return data + struct.pack("<H", crc)


def request_frame(slave, function, address, count, values):
    if not 1 <= slave <= 247 or not 0 <= address < address + count <= 65536:
        raise ValueError("invalid slave or address range")
    if function in READ_LIMITS:
        if len(values) or count > READ_LIMITS[function]:
            raise ValueError("invalid read quantity or payload")
        word = count
    elif function in (5, 6):
        if count != 1 or len(values) != 1 or not 0 <= values[0] <= (1 if function == 5 else 65535):
            raise ValueError("expected a single bit or register")
        word = values[0] * 0xFF00 if function == 5 else values[0]
    else:
        raise ValueError("unsupported function")
    return frame(struct.pack(">BBHH", slave, function, address, word))


def decode(request, reply):
    slave, function, _, word = struct.unpack(">BBHH", request[:6])
    if len(reply) < 5 or frame(reply[:-2]) != reply:
        raise OSError("bad RTU length or CRC")
    if reply[0] != slave:
        raise OSError("wrong slave")
    if reply[1] == (function | 0x80) and len(reply) == 5:
        raise OSError(f"Modbus exception 0x{reply[2]:02x}")
    if reply[1] != function:
        raise OSError("wrong function")
    if function in (5, 6):
        if reply != request:
            raise OSError("wrong write echo")
        return [int(bool(word)) if function == 5 else word]
    size = (word + 7) // 8 if function in (1, 2) else 2 * word
    if reply[2] != size or len(reply) != size + 5:
        raise OSError("wrong read size")
    if function in (1, 2):
        return [(reply[3 + i // 8] >> (i % 8)) & 1 for i in range(word)]
    return list(struct.unpack(f">{word}H", reply[3:-2]))


class SerialLine:
    """One owner. The caller serializes transactions; no reconnect or write retries."""

    def __init__(self, port, baudrate, parity, stopbits, timeout_s):
        speed = getattr(termios, f"B{baudrate}", None)
        if not speed or parity not in ("none", "even", "odd") or stopbits not in (1, 2):
            raise ValueError("invalid serial settings")
        if not 0.01 <= timeout_s <= 5:
            raise ValueError("invalid RTU timeout")
        self.timeout = timeout_s
        self.silence = max(0.00175, 3.5 * (9 + (parity != "none") + stopbits) / baudrate)
        self.fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            fcntl.flock(self.fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            flags = termios.CS8 | termios.CLOCAL | termios.CREAD
            if parity != "none":
                flags |= termios.PARENB
            if parity == "odd":
                flags |= termios.PARODD
            if stopbits == 2:
                flags |= termios.CSTOPB
            attrs = termios.tcgetattr(self.fd)
            attrs[:6] = [0, 0, flags, 0, speed, speed]
            attrs[6][termios.VMIN] = 1
            attrs[6][termios.VTIME] = 0
            termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
        except BaseException:
            self.close()
            raise

    def close(self):
        os.close(self.fd)

    def exchange(self, request, deadline_unix):
        time.sleep(self.silence)
        termios.tcflush(self.fd, termios.TCIFLUSH)
        if deadline_unix and time.time() >= deadline_unix:
            raise TimeoutError("expired before transmission")
        end = time.monotonic() + self.timeout
        if os.write(self.fd, request) != len(request):
            raise OSError("short RTU write")
        reply = bytearray()
        size = 3
        while len(reply) < size:
            remaining = end - time.monotonic()
            if remaining <= 0 or not select.select([self.fd], [], [], remaining)[0]:
                raise TimeoutError("RTU response timeout")
            chunk = os.read(self.fd, size - len(reply))
            if not chunk:
                raise OSError("serial device disconnected")
            reply.extend(chunk)
            if len(reply) == 3:
                if reply[1] & 0x80:
                    size = 5
                elif reply[1] in READ_LIMITS:
                    size = 5 + reply[2]
                else:
                    size = 8
        return decode(request, bytes(reply))


class ModbusMaster:
    """Exact (slave, function, address) write grants; no line means explicit simulation."""

    def __init__(self, line, writable):
        self.line = line
        self.writable = set(writable)
        self.memory = {}

    def transact(self, slave, function, address, count, values, deadline_unix=0.0):
        request = request_frame(slave, function, address, count, values)
        if not math.isfinite(deadline_unix) or (deadline_unix and deadline_unix <= time.time()):
            raise ValueError("invalid or expired deadline")
        if function in (5, 6):
            if (slave, function, address) not in self.writable or not deadline_unix:
                raise ValueError("write requires an allowed target and deadline")
        if self.line is not None:
            return self.line.exchange(request, deadline_unix)
        if function in (5, 6):
            table = 1 if function == 5 else 3
            self.memory[slave, table, address] = values[0]
            return list(values)
        return [self.memory.get((slave, function, i), 0) for i in range(address, address + count)]
