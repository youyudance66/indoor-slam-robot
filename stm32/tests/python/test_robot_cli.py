import sys
import struct
import unittest
import io
import types
from contextlib import redirect_stdout
from unittest.mock import patch
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
import robot_cli as cli
from robot_cli import encode, Decoder, Client, decode_status, decode_info, decode_imu, decode_motion, gateway_velocity_payload

class ProtocolTests(unittest.TestCase):
    def test_golden_frames(self):
        self.assertEqual(encode(4).hex(), "aa55040003")
        self.assertEqual(encode(2).hex(), "aa55020001")
        self.assertEqual(encode(3, b"\x01\x01").hex(), "aa550302010106")
        self.assertEqual(encode(1, struct.pack("<hh",100,0)).hex(), "aa5501046400000068")

    def test_fragmentation_and_noise(self):
        d=Decoder()
        packet=encode(1,b"\xaa\x55\x00\xff")
        self.assertEqual(d.feed(b"\x55\xaa"+packet[:4],0), [])
        self.assertEqual(d.feed(packet[4:]+encode(4),0.01), [(1,b"\xaa\x55\x00\xff"),(4,b"")])

    def test_corruption_and_gap(self):
        d=Decoder()
        self.assertEqual(d.feed(b"\xaa\x55\x01\xff"+encode(4),0), [(4,b"")])
        self.assertEqual(d.feed(encode(4)[:4],0.01), [])
        self.assertEqual(d.feed(encode(4),0.1), [(4,b"")])

    def test_status_offsets(self):
        p=bytearray(60)
        struct.pack_into("<IHHhhhh",p,0,123,19,4,-50,60,-100,100)
        struct.pack_into("<iiiiiHhhiiHHHHH",p,16,-1,2,-3,4,-500,7400,-100,200,-123,456,1,2,3,4,5)
        s=decode_status(p)
        self.assertEqual(s["battery_mv"],7400)
        self.assertEqual(s["yaw_mrad"],-500)
        self.assertEqual(s["counts_left"],-123)
        self.assertEqual(s["timing_overruns"],5)
        struct.pack_into("<H",p,36,65535)
        self.assertIsNone(decode_status(p)["battery_mv"])

    def test_info_and_validation(self):
        p=struct.pack("<BBIIIHHIHHHII",1,1,1400,54400,110000,500,10,20000,800,7000,6400,65536,12345)
        self.assertEqual(decode_info(p)["wheel_diameter_um"],54400)
        with self.assertRaises(ValueError): decode_status(b"")
        with self.assertRaises(ValueError): encode(1,b"x"*65)

    def test_imu_and_motion_units(self):
        p=struct.pack("<IHBBhhhhhhiiihHHH",100,7,0x70,0x69,0,0,1000,10,-20,1000,-10,20,3000,2500,200,3,5)
        s=decode_imu(p)
        self.assertEqual(s["accel_m_s2"],[0.0,0.0,9.80665])
        self.assertEqual(s["gyro_rad_s"],[0.01,-0.02,1.0])
        self.assertEqual(s["temperature_c"],25.0)
        m=decode_motion(struct.pack("<IiiihhHH",200,1000,-500,1571,200,-1000,7,0))
        self.assertEqual(m["y_m"],-0.5)
        self.assertEqual(m["angular_rad_s"],-1.0)
        with self.assertRaises(ValueError): decode_motion(b"")
        with self.assertRaises(ValueError): decode_imu(b"" )

    def test_gateway_deadline_and_wire_values(self):
        p=gateway_velocity_payload(0x12345678,65535,0x00000020,100,-500)
        self.assertEqual(p,struct.pack("<IHIhh",0x12345678,65535,32,100,-500))
        self.assertEqual(Decoder().feed(encode(9,p)),[(9,p)])
        for values in ((0,0,1,100,0),(1,65536,1,100,0),(1,0,1,801,0),(1,0,1,0,6001)):
            with self.assertRaises(ValueError): gateway_velocity_payload(*values)

    def test_gateway_clock_expiry_and_wrap(self):
        c=Client.__new__(Client)
        c.mcu_clock=None
        with self.assertRaises(RuntimeError): c.gateway_deadline()
        c.mcu_clock=(0xfffffff0,10.0)
        with patch("robot_cli.time.monotonic", return_value=10.1):
            self.assertEqual(c.gateway_deadline(),384)
        with patch("robot_cli.time.monotonic", return_value=10.3):
            with self.assertRaises(RuntimeError): c.gateway_deadline()

    def test_gateway_close_waits_for_measured_stop(self):
        c=Client.__new__(Client); c.latest_status=None; events=[]
        c.send=lambda cmd,p: events.append(("send",cmd))
        c.request=lambda cmd,p: events.append(("request",cmd))
        speeds=iter((50,0))
        def receive():
            v=next(speeds);events.append(("speed",v))
            c.latest_status=({"flags":0,"speed_left_mm_s":v,"speed_right_mm_s":v},1.0)
        c.receive=receive
        with patch("robot_cli.time.monotonic", return_value=1.0): c.close_gateway()
        self.assertEqual(events,[("send",1),("request",3),("speed",50),("speed",0),("request",10)])


class GatewaySerial:
    """Serial boundary with fast ACKs before the first 50ms telemetry period."""
    def __init__(self, motion_available=True):
        self.now = 10.0
        self.next_report = 10.05
        self.motion_available = motion_available
        self.buffer = bytearray()
        self.writes = []
        self.closed = False

    def tick(self):
        return 100000 + round((self.now - 10.0) * 1000)

    @property
    def in_waiting(self):
        return len(self.buffer)

    def motion(self):
        return encode(cli.MOTION, struct.pack("<IiiihhHH", self.tick(), 0, 0, 0, 0, 0, 7, 0))

    def write(self, packet):
        command, payload = Decoder().feed(packet)[0]
        self.writes.append((command, payload, self.tick()))
        if command == cli.IMU_QUERY:
            imu = struct.pack("<IHBBhhhhhhiiihHHH", self.tick(), 55, 0x68, 0x68,
                              0, 0, 1000, 0, 0, 0, 0, 0, 0, 2900, 200, 1, 7)
            self.buffer.extend(encode(cli.IMU_REPLY, imu))
            if self.motion_available:
                self.buffer.extend(self.motion())
        self.buffer.extend(encode(cli.ACK, bytes((command, 0))))
        return len(packet)

    def read(self, size):
        self.now += 0.001 if self.buffer else 0.02
        if not self.buffer and self.now >= self.next_report:
            self.next_report = self.now + 0.05
            status = bytearray(60)
            struct.pack_into("<IHH", status, 0, self.tick(), 17, 0)
            struct.pack_into("<H", status, 36, 7800)
            self.buffer.extend(encode(cli.STATUS, status))
            if self.motion_available:
                self.buffer.extend(self.motion())
        chunk = bytes(self.buffer[:size])
        del self.buffer[:size]
        return chunk

    def close(self):
        self.closed = True


class GatewayStartupTests(unittest.TestCase):
    def run_gateway(self, serial):
        module = types.SimpleNamespace(Serial=lambda *args, **kwargs: serial)
        argv = ["robot_cli.py", "--port", "TEST", "gateway-drive", "--session", "0x12345678",
                "--v", "50", "--w", "0", "--seconds", "0.12"]
        with patch.dict(sys.modules, {"serial": module}), patch.object(sys, "argv", argv), \
                patch("robot_cli.time.monotonic", side_effect=lambda: serial.now), redirect_stdout(io.StringIO()):
            cli.main()

    def test_fast_acks_before_periodic_motion_do_not_abort_gateway_start(self):
        serial = GatewaySerial()
        try:
            self.run_gateway(serial)
        except RuntimeError as error:
            self.fail(f"Gateway startup aborted before receiving its initial timestamp: {error}")
        commands = [(cmd, payload) for cmd, payload, _ in serial.writes]
        arm = commands.index((cli.PERIPHERAL, b"\x01\x01"))
        self.assertIn((cli.IMU_QUERY, b""), commands[:arm])
        velocities = [(payload, tick) for cmd, payload, tick in serial.writes if cmd == cli.GATEWAY_VELOCITY]
        self.assertGreaterEqual(len(velocities), 2)
        for sequence, (payload, tick) in enumerate(velocities):
            session, actual_sequence, deadline, v, w = struct.unpack("<IHIhh", payload)
            self.assertEqual((session, actual_sequence, v, w), (0x12345678, sequence, 50, 0))
            self.assertTrue(1 <= (deadline - tick) & 0xffffffff <= 500)
        self.assertEqual(commands[-1], (cli.GATEWAY_SESSION, b"\0\0\0\0"))
        self.assertTrue(serial.closed)

    def test_status_and_imu_without_motion_timestamp_never_arm(self):
        serial = GatewaySerial(motion_available=False)
        with self.assertRaisesRegex(RuntimeError, "no fresh STM32 motion timestamp"):
            self.run_gateway(serial)
        commands = [(cmd, payload) for cmd, payload, _ in serial.writes]
        self.assertNotIn((cli.PERIPHERAL, b"\x01\x01"), commands)
        self.assertFalse(any(cmd == cli.GATEWAY_VELOCITY for cmd, _ in commands))
        self.assertEqual(commands[-1], (cli.GATEWAY_SESSION, b"\0\0\0\0"))
        self.assertTrue(serial.closed)


if __name__=="__main__": unittest.main()
