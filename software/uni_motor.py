"""
Python API for the NEMA-17 motor controller block

Thread-safe: a background thread continuously reads the serial port and
dispatches responses to waiting callers (matched by req_id). Unsolicited
or late responses are stored in a small ring buffer so the serial port
never overflows
"""

from __future__ import annotations
import struct
import threading
import time
import queue
from dataclasses import dataclass, field
from enum import IntEnum
from typing import Optional, Dict, Any, List
import serial


REQ_SIGNATURE = 0x75096D69  # "u<09>mi"
RES_SIGNATURE = 0x75096D6F  # "u<09>mo"

HEADER_FMT = "<IBH"
HEADER_SIZE = struct.calcsize(HEADER_FMT)
CRC_SIZE = 2

class Opcode(IntEnum):
    # config
    RESET_CONFIG       = 0x00  # OP_RESET_CONF
    SET_MOTOR_ID       = 0x01  # OP_SET_ID
    SET_HOME_POSITION  = 0x02  # OP_SET_HOME
    SET_ANGLE_LIMITS   = 0x03  # OP_SET_ANG_LIM
    SET_MAX_SPEED      = 0x04  # OP_SET_MAX_SPEED
    SET_MAX_ACCEL      = 0x05  # OP_SET_MAX_ACCEL
    INVERT_DIRECTION   = 0x06  # OP_INV_DIR
    # motion
    ABSOLUTE_MOVE      = 0x10  # OP_MOVE_ABS
    RELATIVE_MOVE      = 0x11  # OP_MOVE_REL
    MOVE_WITH_SPEED    = 0x12  # OP_MOVE_SPEED
    MOVE_TO_HOME       = 0x13  # OP_MOVE_HOME
    PAUSE_MOTION       = 0x14  # OP_PAUSE
    SKIP_MOTION        = 0x15  # OP_SKIP
    # telemetry
    GET_STATUS         = 0x20  # OP_GET_STATUS
    GET_CURR_REQUEST   = 0x21  # OP_GET_CURR_REQ
    IS_PAUSED          = 0x22  # OP_IS_PAUSED
    GET_ANGLE          = 0x23  # OP_GET_ANGLE
    GET_SPEED          = 0x24  # OP_GET_SPEED
    GET_RAW_ANGLE      = 0x25  # OP_GET_RAW
    GET_TARGET_ANGLE   = 0x26  # OP_GET_TAR_ANGLE
    GET_INITIAL_SPEED  = 0x27  # OP_GET_TAR_SPEED
    GET_TARGET_ACCEL   = 0x28  # OP_GET_TAR_ACCEL
    GET_MOTOR_ID       = 0x29  # OP_GET_ID
    GET_CONFIG         = 0x2A  # OP_GET_CONF


class Status(IntEnum):
    STARTED      = 0x00  # RES_STARTED
    COMPLETED    = 0x01  # RES_COMPLETED
    HIT_LIMITS   = 0x02  # RES_HIT_LIMITS
    QUEUE_FULL   = 0x03  # RES_QUEUE_FULL
    ENDLESS_ACT  = 0x04  # RES_ENDLESS_ACT

TERMINAL_STATUSES = frozenset({
    Status.COMPLETED,
    Status.HIT_LIMITS,
    Status.ENDLESS_ACT,
    Status.QUEUE_FULL,
})


def crc16_modbus(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            if crc & 1:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc & 0xFFFF


@dataclass
class Config:
    motor_id: int = 0
    home_position: int = 0
    min_angle: int = 0
    max_angle: int = 0
    max_speed: int = 1500000
    max_accel: int = 8000
    basic_direction: int = 0

    _FMT = "<IIiiIhB"
    _SIZE = struct.calcsize(_FMT)

    def pack(self) -> bytes:
        return struct.pack(
            self._FMT,
            self.motor_id, self.home_position,
            self.min_angle, self.max_angle,
            self.max_speed, self.max_accel,
            self.basic_direction,
        )

    @classmethod
    def unpack(cls, data: bytes) -> "Config":
        vals = struct.unpack(cls._FMT, data[:cls._SIZE])
        return cls(*vals)

@dataclass
class MotorStatus:
    curr_request: int
    is_paused: int
    curr_angle: int
    curr_speed: int
    raw_angle: int
    target_angle: int
    init_speed: int
    target_accel: int

    _FMT = "<HBiIHiIh"
    _SIZE = struct.calcsize(_FMT)

    def pack(self) -> bytes:
        return struct.pack(
            self._FMT,
            self.curr_request, self.is_paused, self.curr_angle,
            self.curr_speed, self.raw_angle, self.target_angle,
            self.init_speed, self.target_accel,
        )

    @classmethod
    def unpack(cls, data: bytes) -> "MotorStatus":
        vals = struct.unpack(cls._FMT, data[:cls._SIZE])
        return cls(*vals)

@dataclass
class Response:
    req_id: int
    status: Status
    payload: bytes = b""

    def __repr__(self) -> str:
        return (f"Response(req_id={self.req_id}, status={self.status.name}, "
                f"payload_len={len(self.payload)})")


# background serial reader
class _SerialReader(threading.Thread):
    """Continuously drains the serial port and dispatches frames by req_id"""

    def __init__(self, ser: serial.Serial, api: "MotorAPI"):
        super().__init__(daemon=True)
        self.ser = ser
        self.api = api
        self._stop_evt = threading.Event()

    def stop(self):
        self._stop_evt.set()

    def _read_exact(self, read_num: int) -> Optional[bytes]:
        buffer = bytearray()
        while len(buffer) < read_num and not self._stop_evt.is_set():
            chunk = self.ser.read(read_num - len(buffer))
            if chunk:
                buffer.extend(chunk)
            else:
                time.sleep(0.001)
        if len(buffer) < read_num:
            return None
        return bytes(buffer)

    def run(self):
        while not self._stop_evt.is_set():
            try:
                header = self._read_exact(HEADER_SIZE)
                if header is None:
                    break
                sig, data_size, req_id = struct.unpack(HEADER_FMT, header)
                if sig != RES_SIGNATURE:
                    continue  # resync

                if data_size - 2 < 1:
                    continue
                body = self._read_exact(data_size - 2)
                if body is None:
                    break
                crc_bytes = self._read_exact(CRC_SIZE)
                if crc_bytes is None:
                    break

                crc_data = struct.pack("<H", req_id) + body
                if crc16_modbus(crc_data) != struct.unpack("<H", crc_bytes)[0]:
                    continue  # corrupted frame

                status_byte = body[0]
                payload = body[1:]
                try:
                    status = Status(status_byte)
                except ValueError:
                    status = status_byte

                self.api._dispatch(
                    Response(req_id=req_id, status=status, payload=payload)
                )
            except serial.SerialException:
                break
            except Exception:
                continue


# main API
class MotorAPI:
    """
    High-level API for the NEMA-17 motor controller block

    Usage example:
        with MotorAPI("/dev/ttyUSB0") as api:
            api.absolute_move_sync(angle=90000, speed=10000, accel=500)
            st = api.get_status()
    """

    def __init__(self, port: str, timeout: float = 2.0):
        self.port = port
        self.baudrate = 115200
        self.timeout = timeout

        self._ser: Optional[serial.Serial] = None
        self._reader: Optional[_SerialReader] = None
        self._lock = threading.Lock()
        self._req_id = 0

        self._pending: Dict[int, "queue.Queue[Response]"] = {}
        self._unsolicited: "queue.Queue[Response]" = queue.Queue(maxsize=256)

    def open(self):
        self._ser = serial.Serial(self.port, self.baudrate, timeout=0.05)
        self._ser.reset_input_buffer()
        self._reader = _SerialReader(self._ser, self)
        self._reader.start()

    def close(self):
        if self._reader:
            self._reader.stop()
            self._reader.join(timeout=1.0)
        if self._ser:
            self._ser.close()
        self._ser = None
        self._reader = None

    def __enter__(self):
        self.open()
        return self

    def __exit__(self, *exc):
        self.close()


    def _dispatch(self, resp: Response):
        with self._lock:
            q = self._pending.get(resp.req_id)
        if q is not None:
            q.put(resp)
        else:
            try:
                self._unsolicited.put_nowait(resp)
            except queue.Full:
                try:
                    self._unsolicited.get_nowait()
                except queue.Empty:
                    pass
                try:
                    self._unsolicited.put_nowait(resp)
                except queue.Full:
                    pass

    def _next_req_id(self) -> int:
        with self._lock:
            self._req_id = (self._req_id + 1) & 0xFFFF
            return self._req_id

    def _build_frame(self, req_id: int, opcode: int, payload: bytes) -> bytes:
        data_size = 2 + 1 + len(payload)
        data_block = struct.pack("<HB", req_id, opcode) + payload
        crc = crc16_modbus(data_block)
        return struct.pack("<IB", REQ_SIGNATURE, data_size) + data_block + struct.pack("<H", crc)

    def _write_frame(self, frame: bytes):
        if self._ser is None:
            raise RuntimeError("serial port not open")
        with self._lock:
            self._ser.write(frame)
            self._ser.flush()

    def _request(self, opcode: int, payload: bytes = b"", timeout: Optional[float] = None) -> Optional[Response]:
        """
        Send a command and return the FIRST response for this req_id
        use for telemetry, config, and other single-frame commands
        """
        req_id = self._next_req_id()
        frame = self._build_frame(req_id, opcode, payload)

        q: "queue.Queue[Response]" = queue.Queue()
        with self._lock:
            self._pending[req_id] = q

        self._write_frame(frame)

        timeout = self.timeout if timeout is None else timeout
        try:
            return q.get(timeout=timeout)
        except queue.Empty:
            return None
        finally:
            with self._lock:
                self._pending.pop(req_id, None)

    def _request_terminal(self, opcode: int, payload: bytes = b"",
                          timeout: Optional[float] = None
                          ) -> Optional[Response]:
        """
        Send a motion command (ABSOLUTE_MOVE / RELATIVE_MOVE / MOVE_TO_HOME)
        and wait until a TERMINAL response arrives for this req_id (anything
        except RES_STARTED)
        """
        req_id = self._next_req_id()
        frame = self._build_frame(req_id, opcode, payload)

        q: "queue.Queue[Response]" = queue.Queue()
        with self._lock:
            self._pending[req_id] = q

        self._write_frame(frame)

        timeout = self.timeout if timeout is None else timeout
        deadline = time.monotonic() + timeout
        try:
            while True:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return None
                try:
                    resp = q.get(timeout=remaining)
                except queue.Empty:
                    return None
                if resp.status in TERMINAL_STATUSES:
                    return resp
        finally:
            with self._lock:
                self._pending.pop(req_id, None)


    # config commands
    def reset_config(self) -> Optional[Response]:
        """Reset config"""
        return self._request(Opcode.RESET_CONFIG)

    def set_motor_id(self, motor_id: int) -> Optional[Response]:
        """Set motor block id"""
        return self._request(Opcode.SET_MOTOR_ID, struct.pack("<I", motor_id))

    def set_home_position(self, angle_mdeg: int) -> Optional[Response]:
        """Set home position in mDeg (from 0 to 360000)"""
        return self._request(Opcode.SET_HOME_POSITION, struct.pack("<I", angle_mdeg))

    def set_angle_limits(self, min_angle: int = 0, max_angle: int = 0) -> Optional[Response]:
        """Set angle limits in mDeg (each from -180000 to 180000)"""
        return self._request(
            Opcode.SET_ANGLE_LIMITS, struct.pack("<ii", min_angle, max_angle)
        )

    def set_max_speed(self, max_speed: int) -> Optional[Response]:
        """Set speed limit in mDeg/s (from 7 to 1500000)"""
        return self._request(Opcode.SET_MAX_SPEED, struct.pack("<I", max_speed))

    def set_max_accel(self, max_accel: int) -> Optional[Response]:
        """Set accel limit in Deg/(s^2) (from 0 to 8000)"""
        return self._request(Opcode.SET_MAX_ACCEL, struct.pack("<H", max_accel))

    def invert_direction(self) -> Optional[Response]:
        """Toggle current basic direction"""
        return self._request(Opcode.INVERT_DIRECTION)
    
    # motion commands (ACK-only)
    def absolute_move(self, angle: int, speed: int, accel: int) -> Optional[Response]:
        """Async absolute move (relative to home position)"""
        return self._request(
            Opcode.ABSOLUTE_MOVE, struct.pack("<iIh", angle, speed, accel)
        )

    def relative_move(self, delta: int, speed: int, accel: int) -> Optional[Response]:
        """Async relative move (relative to current angle)"""
        return self._request(
            Opcode.RELATIVE_MOVE, struct.pack("<iIh", delta, speed, accel)
        )

    def move_with_speed(self, direction: int, speed: int, accel: int) -> Optional[Response]:
        """Start move with certain speed and acceleration"""
        return self._request(
            Opcode.MOVE_WITH_SPEED, struct.pack("<bIh", direction, speed, accel)
        )

    def move_to_home(self, speed: int, accel: int) -> Optional[Response]:
        """Async move to home position"""
        return self._request(
            Opcode.MOVE_TO_HOME, struct.pack("<IH", speed, accel)
        )

    # motion commands (synchronous, wait for terminal frame)
    def absolute_move_sync(self, angle: int, speed: int, accel: int, timeout: Optional[float] = None) -> Optional[Response]:
        """Sync (wait for terimation) absolute move (relative to home position)"""
        return self._request_terminal(
            Opcode.ABSOLUTE_MOVE, struct.pack("<iIh", angle, speed, accel),
            timeout=timeout,
        )

    def relative_move_sync(self, delta: int, speed: int, accel: int, timeout: Optional[float] = None) -> Optional[Response]:
        """Sync (wait for terimation) relative move (relative to current angle)"""
        return self._request_terminal(
            Opcode.RELATIVE_MOVE, struct.pack("<iIh", delta, speed, accel),
            timeout=timeout,
        )

    def move_to_home_sync(self, speed: int, accel: int, timeout: Optional[float] = None) -> Optional[Response]:
        """Sync (wait for terimation) move to home position"""
        return self._request_terminal(
            Opcode.MOVE_TO_HOME, struct.pack("<IH", speed, accel),
            timeout=timeout,
        )

    # motion control
    def pause_motion(self) -> Optional[Response]:
        """Toggle pause on current motion"""
        return self._request(Opcode.PAUSE_MOTION)

    def skip_motion(self) -> Optional[Response]:
        """Skip current motion"""
        return self._request(Opcode.SKIP_MOTION)

    # telemetry
    def get_status(self) -> Optional[MotorStatus]:
        """Get statu structure"""
        res = self._request(Opcode.GET_STATUS)
        if res is None or len(res.payload) < MotorStatus._SIZE:
            return None
        return MotorStatus.unpack(res.payload)

    def get_current_request(self) -> Optional[int]:
        """Get request_id of current motion"""
        res = self._request(Opcode.GET_CURR_REQUEST)
        if res is None or len(res.payload) < 2:
            return None
        return struct.unpack("<H", res.payload[:2])[0]

    def is_paused(self) -> Optional[bool]:
        """Is current motion is paused"""
        res = self._request(Opcode.IS_PAUSED)
        if res is None or len(res.payload) < 1:
            return None
        return bool(res.payload[0])

    def get_angle(self) -> Optional[int]:
        """Get current angle (relative to home, if in motion -> multiturn angle)"""
        res = self._request(Opcode.GET_ANGLE)
        if res is None or len(res.payload) < 4:
            return None
        return struct.unpack("<i", res.payload[:4])[0]

    def get_speed(self) -> Optional[int]:
        """Get current speed in mDeg/s"""
        res = self._request(Opcode.GET_SPEED)
        if res is None or len(res.payload) < 4:
            return None
        return struct.unpack("<I", res.payload[:4])[0]

    def get_raw_angle(self) -> Optional[int]:
        """Get current raw angle from sensor (from 0 to 4096)"""
        res = self._request(Opcode.GET_RAW_ANGLE)
        if res is None or len(res.payload) < 2:
            return None
        return struct.unpack("<H", res.payload[:2])[0]

    def get_target_angle(self) -> Optional[int]:
        """Get target angle of current motion"""
        res = self._request(Opcode.GET_TARGET_ANGLE)
        if res is None or len(res.payload) < 4:
            return None
        return struct.unpack("<i", res.payload[:4])[0]

    def get_initial_speed(self) -> Optional[int]:
        """Get initial speed of current motion"""
        res = self._request(Opcode.GET_INITIAL_SPEED)
        if res is None or len(res.payload) < 4:
            return None
        return struct.unpack("<I", res.payload[:4])[0]

    def get_target_accel(self) -> Optional[int]:
        """Get target acceleration of current motion"""
        res = self._request(Opcode.GET_TARGET_ACCEL)
        if res is None or len(res.payload) < 2:
            return None
        return struct.unpack("<h", res.payload[:2])[0]

    def get_motor_id(self) -> Optional[int]:
        """Get motor block id"""
        res = self._request(Opcode.GET_MOTOR_ID)
        if res is None or len(res.payload) < 4:
            return None
        return struct.unpack("<I", res.payload[:4])[0]

    def get_config(self) -> Optional[Config]:
        """Get config structure"""
        res = self._request(Opcode.GET_CONFIG)
        if res is None or len(res.payload) < Config._SIZE:
            return None
        return Config.unpack(res.payload)

    # unsolicited handling
    def send_async(self, opcode: int, payload: bytes = b"") -> int:
        """Send without waiting. Returns the assigned req_id"""
        req_id = self._next_req_id()
        frame = self._build_frame(req_id, opcode, payload)
        self._write_frame(frame)
        return req_id

    def get_unsolicited(self, timeout: float = 0.1) -> Optional[Response]:
        try:
            return self._unsolicited.get(timeout=timeout)
        except queue.Empty:
            return None

    def drain_unsolicited(self) -> List[Response]:
        out = []
        while True:
            try:
                out.append(self._unsolicited.get_nowait())
            except queue.Empty:
                break
        return out





# test
if __name__ == "__main__":
    import sys
    port = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyUSB0"

    with MotorAPI(port) as api:
        print("Motor ID:", api.get_motor_id())
        print("Config:", api.get_config())
        print("Status:", api.get_status())

        res = api.absolute_move_sync(angle=90000, speed=10000, accel=500)
        print("Move result:", res)
        if res and res.status == Status.COMPLETED:
            print("reached target")
        elif res and res.status == Status.HIT_LIMITS:
            print("hit angle limit")
        elif res and res.status == Status.ENDLESS_ACT:
            print("rejected: unreachable")
        elif res is None:
            print("timeout")

        api.move_with_speed(direction=-1, speed=5000, accel=500)
        time.sleep(2)
        api.skip_motion()