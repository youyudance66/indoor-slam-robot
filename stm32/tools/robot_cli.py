"""STM32 UART bench tool. Standard library offline; pyserial only for --port.
This is a firmware test client, not the ESP32 gateway or a ROS node.
"""
import argparse
import json
import secrets
import struct
import sys
import time

HEADER = b"\xaa\x55"
MAX_PAYLOAD = 64
VELOCITY, QUERY, PERIPHERAL, ESTOP, PID, INFO = range(1, 7)
IMU_QUERY, IMU_CONFIG, GATEWAY_VELOCITY, GATEWAY_SESSION = range(7, 11)
ACK, STATUS, INFO_REPLY, LOG = 0x80, 0x81, 0x82, 0x90
IMU_REPLY, MOTION = 0x83, 0x84


def encode(command, payload=b""):
    if len(payload) > MAX_PAYLOAD:
        raise ValueError("payload exceeds 64 bytes")
    body = HEADER + bytes((command, len(payload))) + payload
    return body + bytes((sum(body) & 255,))


class Decoder:
    def __init__(self):
        self.buffer = bytearray()
        self.last_byte = None

    def feed(self, data, now=None):
        now = time.monotonic() if now is None else now
        if data and self.last_byte is not None and now - self.last_byte > 0.050:
            self.buffer.clear()
        if data:
            self.last_byte = now
        self.buffer.extend(data)
        result = []
        while self.buffer:
            if self.buffer[0] != 0xAA:
                del self.buffer[0]
                continue
            if len(self.buffer) < 2:
                break
            if self.buffer[1] != 0x55:
                del self.buffer[0]
                continue
            if len(self.buffer) < 4:
                break
            length = self.buffer[3]
            if length > MAX_PAYLOAD:
                del self.buffer[0]
                continue
            total = length + 5
            if len(self.buffer) < total:
                break
            if sum(self.buffer[:total-1]) & 255 != self.buffer[total-1]:
                del self.buffer[0]
                continue
            result.append((self.buffer[2], bytes(self.buffer[4:total-1])))
            del self.buffer[:total]
        return result


def decode_status(p):
    if len(p) != 60:
        raise ValueError("status payload must be 60 bytes")
    def read(fmt, offset):
        return struct.unpack_from("<" + fmt, p, offset)[0]
    return {
        "time_ms": read("I", 0), "flags": read("H", 4), "faults": read("H", 6),
        "speed_left_mm_s": read("h", 8), "speed_right_mm_s": read("h", 10),
        "target_left_mm_s": read("h", 12), "target_right_mm_s": read("h", 14),
        "distance_left_mm": read("i", 16), "distance_right_mm": read("i", 20),
        "x_mm": read("i", 24), "y_mm": read("i", 28), "yaw_mrad": read("i", 32),
        "battery_mv": None if read("H", 36) == 65535 else read("H", 36),
        "duty_left_permille": read("h", 38), "duty_right_permille": read("h", 40),
        "counts_left": read("i", 42), "counts_right": read("i", 46),
        "rx_overflow": read("H", 50), "uart_errors": read("H", 52),
        "bad_checksum": read("H", 54), "tx_drops": read("H", 56),
        "timing_overruns": read("H", 58),
    }


def decode_info(p):
    if len(p) != 36:
        raise ValueError("info payload must be 36 bytes")
    names = ("protocol_version", "board_profile", "encoder_cpr", "wheel_diameter_um",
             "track_width_um", "timeout_ms", "control_ms", "pwm_hz", "max_linear_mm_s",
             "battery_warn_mv", "battery_stop_mv", "firmware_version", "max_control_cycles")
    return dict(zip(names, struct.unpack("<BBIIIHHIHHHII", p)))


def decode_imu(p):
    if len(p) != 40:
        raise ValueError("IMU payload must be 40 bytes")
    v = struct.unpack("<IHBBhhhhhhiiihHHH", p)
    return {"sample_ms": v[0], "flags": v[1], "who_am_i": v[2], "address": v[3],
            "accel_m_s2": [a*9.80665/1000 for a in v[4:7]],
            "gyro_rad_s": [g/1000 for g in v[7:10]],
            "roll_rad": v[10]/1000, "pitch_rad": v[11]/1000, "yaw_rad": v[12]/1000,
            "temperature_c": v[13]/100, "calibration_samples": v[14],
            "i2c_errors": v[15], "age_ms": None if v[16] == 65535 else v[16]}


def decode_motion(p):
    if len(p) != 24:
        raise ValueError("motion payload must be 24 bytes")
    t, x, y, yaw, v, w, flags, _ = struct.unpack("<IiiihhHH", p)
    return {"sample_ms": t, "x_m": x/1000, "y_m": y/1000, "yaw_rad": yaw/1000,
            "linear_m_s": v/1000, "angular_rad_s": w/1000, "flags": flags}


def gateway_velocity_payload(session, sequence, deadline_ms, v, w):
    if not (0 < session <= 0xffffffff and 0 <= sequence <= 65535 and
            0 <= deadline_ms <= 0xffffffff and -800 <= v <= 800 and -6000 <= w <= 6000):
        raise ValueError("invalid session/sequence/deadline or velocity range")
    return struct.pack("<IHIhh", session, sequence, deadline_ms, v, w)


class Client:
    def __init__(self, port):
        try:
            import serial
        except ImportError as exc:
            raise RuntimeError("Install pyserial in your Python environment: python -m pip install pyserial") from exc
        self.port = serial.Serial(port, 115200, timeout=0.02, write_timeout=0.2)
        self.decoder = Decoder()
        self.last_print = 0.0
        self.status_print_interval = 0.2
        self.last_imu_print = 0.0
        self.mcu_clock = None
        self.latest_status = None

    def send(self, command, payload=b""):
        packet = encode(command, payload)
        if self.port.write(packet) != len(packet):
            raise RuntimeError("short serial write")

    def receive(self, show_status=True):
        frames = self.decoder.feed(self.port.read(max(1, min(1024, self.port.in_waiting))))
        for command, payload in frames:
            if command == MOTION:
                self.mcu_clock = (decode_motion(payload)["sample_ms"], time.monotonic())
            if command == STATUS:
                self.latest_status = (decode_status(payload), time.monotonic())
            if command == STATUS and show_status and time.monotonic() - self.last_print >= self.status_print_interval:
                print(json.dumps(decode_status(payload), ensure_ascii=False))
                self.last_print = time.monotonic()
            elif command == INFO_REPLY:
                print(json.dumps(decode_info(payload), ensure_ascii=False))
            elif command == IMU_REPLY and time.monotonic() - self.last_imu_print >= 0.5:
                print("IMU:", json.dumps(decode_imu(payload), ensure_ascii=False))
                self.last_imu_print = time.monotonic()
            elif command == LOG:
                print("LOG:", payload.decode("utf-8", errors="replace"))
        return frames

    def request(self, command, payload=b""):
        self.send(command, payload)
        deadline = time.monotonic() + 0.5
        while time.monotonic() < deadline:
            for code, data in self.receive():
                if code == ACK and len(data) == 2 and data[0] == command:
                    if data[1] != 0:
                        raise RuntimeError(f"command 0x{command:02X} rejected, result={data[1]}")
                    return
        raise RuntimeError("no ACK within 500ms; check port, wiring and firmware")

    def close(self):
        self.port.close()

    def gateway_deadline(self):
        if self.mcu_clock is None or time.monotonic() - self.mcu_clock[1] > 0.2:
            raise RuntimeError("no fresh STM32 motion timestamp; refusing motion")
        tick, observed = self.mcu_clock
        return (tick + round((time.monotonic()-observed)*1000) + 300) & 0xffffffff

    def close_gateway(self):
        # Closing a session is interlocked on actual wheel speed, not just PWM.
        self.send(VELOCITY, b"\0\0\0\0")
        self.request(PERIPHERAL, b"\x01\x00")
        begin = time.monotonic()
        while time.monotonic()-begin < 2.0:
            self.receive()
            if self.latest_status is not None:
                s, received = self.latest_status
                if (received >= begin and not s["flags"] & 2 and
                        abs(s["speed_left_mm_s"]) <= 20 and abs(s["speed_right_mm_s"]) <= 20):
                    self.request(GATEWAY_SESSION, b"\0\0\0\0")
                    return
        raise RuntimeError("motors disarmed; no stationary confirmation to close session; retry gateway-close after stopping")


def arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", help="3.3V USB-TTL serial port, e.g. COM6")
    parser.add_argument("--hex", action="store_true", help="print one frame offline without opening a port")
    subs = parser.add_subparsers(dest="action", required=True)
    for name in ("status", "info", "imu", "imu-calibrate", "gateway-close", "enable", "disable", "clear", "zero", "stop", "monitor"):
        sub = subs.add_parser(name)
        if name == "monitor":
            sub.add_argument("--seconds", type=float, default=10)
    fusion = subs.add_parser("fusion", help="disarmed only; select odometry source in RAM")
    fusion.add_argument("--mode", choices=("wheel", "imu"), required=True)
    for action in ("drive", "gateway-drive"):
        drive = subs.add_parser(action, help="arm and stream 20Hz; stop/disarm on exit")
        drive.add_argument("--v", type=int, default=50, help="mm/s, -800..800")
        drive.add_argument("--w", type=int, default=0, help="mrad/s, -6000..6000; positive=CCW")
        drive.add_argument("--seconds", type=float, default=2)
        drive.add_argument("--full-status", action="store_true",
                           help="print every received STATUS frame for low-speed diagnostics")
        if action == "gateway-drive":
            drive.add_argument("--session", type=lambda x: int(x, 0), help="nonzero uint32; random by default")
            drive.add_argument("--deadline", type=lambda x: int(x, 0), help="offline --hex STM32 absolute deadline only")
    pid = subs.add_parser("pid", help="volatile PID gains; motors must be disarmed")
    pid.add_argument("--wheel", choices=("left", "right", "both"), default="both")
    for name, default in (("kp", 1.0), ("ki", 2.0), ("kd", 0.0)):
        pid.add_argument("--" + name, type=float, default=default)
    return parser, parser.parse_args()


def main():
    parser, args = arguments()
    payload = b""
    command = {"status": QUERY, "info": INFO, "stop": ESTOP, "monitor": QUERY,
               "enable": PERIPHERAL, "disable": PERIPHERAL, "clear": PERIPHERAL,
               "zero": PERIPHERAL, "drive": VELOCITY, "gateway-drive": GATEWAY_VELOCITY,
               "imu": IMU_QUERY, "imu-calibrate": IMU_CONFIG, "fusion": IMU_CONFIG,
               "gateway-close": GATEWAY_SESSION,"pid": PID}[args.action]
    if args.action in ("enable", "disable", "clear", "zero"):
        payload = {"enable": b"\x01\x01", "disable": b"\x01\x00",
                   "clear": b"\x02\xa5", "zero": b"\x03\xa5"}[args.action]
    if args.action in ("drive", "gateway-drive"):
        if not (-800 <= args.v <= 800 and -6000 <= args.w <= 6000 and 0 < args.seconds <= 1800):
            parser.error("drive requires |v|<=800, |w|<=6000, 0<seconds<=1800")
        payload = struct.pack("<hh", args.v, args.w)
    if args.action == "imu-calibrate":
        payload = b"\x00"
    if args.action == "gateway-close":
        payload = b"\0\0\0\0"
    if args.action == "fusion":
        payload = b"\x01" if args.mode == "wheel" else b"\x02"
    if args.action == "pid":
        if not (0 < args.kp <= 100 and 0 <= args.ki <= 100 and 0 <= args.kd <= 10):
            parser.error("PID requires 0<kp<=100, 0<=ki<=100, 0<=kd<=10")
        payload = struct.pack("<Biii", ("left", "right", "both").index(args.wheel),
                              round(args.kp*1000), round(args.ki*1000), round(args.kd*1000))
    if args.hex:
        if args.action == "gateway-drive":
            if args.session is None or args.deadline is None:
                parser.error("offline gateway-drive requires --session and --deadline")
            payload = gateway_velocity_payload(args.session, 0, args.deadline, args.v, args.w)
        print(encode(command, payload).hex(" "))
        return
    if not args.port:
        parser.error("specify --port or use --hex for offline encoding")
    client = Client(args.port)
    if args.action in ("drive", "gateway-drive") and args.full_status:
        client.status_print_interval = 0.0
    try:
        if args.action in ("drive", "gateway-drive"):
            gateway = args.action == "gateway-drive"
            session = (args.session or secrets.randbelow(0xffffffff)+1) if gateway else 0
            sequence = 0
            try:
                if gateway:
                    if args.deadline is not None:
                        parser.error("--deadline is for --hex only")
                    if not 0 < session <= 0xffffffff:
                        raise ValueError("session must be nonzero uint32")
                    client.request(PERIPHERAL, b"\x01\x00")
                    client.request(GATEWAY_SESSION, struct.pack("<I", session))
                    # Fast ACKs can precede periodic MOTION; acquire a clock before ARM.
                    client.request(IMU_QUERY)
                    client.gateway_deadline()
                client.request(PERIPHERAL, b"\x01\x01")
                deadline = time.monotonic() + args.seconds
                next_send = 0.0
                while time.monotonic() < deadline:
                    now = time.monotonic()
                    if now >= next_send:
                        if gateway:
                            payload = gateway_velocity_payload(session, sequence, client.gateway_deadline(), args.v, args.w)
                            sequence = (sequence+1) & 65535
                        client.send(command, payload)
                        next_send = now + 0.05
                    for code, data in client.receive():
                        if code == ACK and len(data) == 2 and data[1]:
                            raise RuntimeError(f"drive rejected: {data.hex()}")
            finally:
                if gateway:
                    client.close_gateway()
                else:
                    client.send(VELOCITY, b"\0\0\0\0")
                    client.send(PERIPHERAL, b"\x01\x00")
        elif args.action == "monitor":
            deadline = time.monotonic() + args.seconds
            while time.monotonic() < deadline:
                client.receive()
        else:
            client.request(command, payload)
            deadline = time.monotonic() + 0.2
            while time.monotonic() < deadline:
                client.receive()
    finally:
        client.close()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
    except (RuntimeError, OSError, ValueError) as error:
        print(f"ERROR: {error}", file=sys.stderr)
        sys.exit(1)
