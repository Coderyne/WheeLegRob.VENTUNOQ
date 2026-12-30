"""VentunoQ 旧版 CDC 监视器，默认只接收数据。"""
import argparse
import binascii
import math
import struct
import time

HEADER = b"\xaa\x55"
TLM = struct.Struct("<23f4B")
CMD = struct.Struct("<6fB")
FIELDS = ("timestamp roll pitch yaw gyro_x gyro_y gyro_z accel_x accel_y accel_z "
          "vel_n pos_n theta_L L0_L wheel_T_L Tp_L d_theta_L theta_R L0_R "
          "wheel_T_R Tp_R d_theta_R battery_voltage start_flag jump_flag contact_L contact_R").split()


def packet(kind, payload):
    body = bytes((kind, len(payload))) + payload
    return HEADER + body + struct.pack("<H", binascii.crc_hqx(body, 0xffff))


def command(flags, speed=0., yaw_rate=0., roll=0., height=0., stamp=None):
    return packet(2, CMD.pack(time.time() if stamp is None else stamp,
                              speed, yaw_rate, roll, height, 0., flags))


class Decoder:
    def __init__(self):
        self.data = bytearray()
        self.bad = 0

    def feed(self, block):
        self.data.extend(block)
        while len(self.data) >= 4:
            i = self.data.find(HEADER)
            if i < 0:
                del self.data[:-1]
                break
            del self.data[:i]
            if len(self.data) < 4:
                break
            if self.data[2:4] != bytes((1, TLM.size)):
                self.bad += 1
                del self.data[0]
                continue
            if len(self.data) < 102:
                break
            if binascii.crc_hqx(self.data[2:100], 0xffff) != int.from_bytes(self.data[100:102], "little"):
                self.bad += 1
                del self.data[0]
                continue
            values = TLM.unpack_from(self.data, 4)
            del self.data[:102]
            yield dict(zip(FIELDS, values))


def selftest():
    assert command(1, .5, -.25, .125, .25, 1).hex() == "aa5502190000803f0000003f000080be0000003e0000803e0000000001a39f"
    f = packet(1, TLM.pack(*range(1, 24), 1, 0, 1, 0))
    assert len(f) == 102 and f[-2:] == b"\x6b\x2e"
    for split in range(103):
        d = Decoder()
        assert not list(d.feed(b"junk" + f[:-1] + b"\x00"))
        result = list(d.feed(f[:split])) + list(d.feed(f[split:] + f))
        assert len(result) == 2 and result[0]["L0_R"] == 19 and d.bad == 1
    print("PASS: command vector and telemetry at all packet splits")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", nargs="?", help="COM7 or /dev/ttyACM0")
    parser.add_argument("--self-test", action="store_true")
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--start-once", action="store_true",
                       help="send one zero-speed ENABLE and exit without STOP; robot stays active")
    group.add_argument("--stop", action="store_true", help="send one soft stop")
    group.add_argument("--disable", action="store_true", help="send one ENABLE=0")
    group.add_argument("--estop", action="store_true", help="latch emergency stop")
    group.add_argument("--enable", type=float, metavar="SECONDS",
                       help="send 50 Hz motion commands then STOP, robot may move")
    for name in ("speed", "yaw-rate", "roll", "height"):
        parser.add_argument("--" + name, type=float, default=0.)
    args = parser.parse_args()
    if args.self_test:
        return selftest()
    if not args.port:
        parser.error("provide a serial port")
    values = args.speed, args.yaw_rate, args.roll, args.height
    if args.enable is not None:
        if not math.isfinite(args.enable) or args.enable <= 0:
            parser.error("duration must be finite and positive")
        if not all(math.isfinite(x) for x in values) or abs(args.speed)>2 or abs(args.yaw_rate)>2.5 or abs(args.roll)>.4 or not (args.height==0 or .15<=args.height<=.32):
            parser.error("check motion targets and units")
    elif any(values):
        parser.error("motion targets require --enable")
    import serial
    with serial.Serial(args.port, 115200, timeout=.01, write_timeout=.2) as port:
        if args.start_once:
            port.write(command(1))
            port.flush()
            print("ENABLE sent once. No STOP sent. Check robot state before leaving.")
            return
        if args.stop or args.disable or args.estop:
            port.write(command(4 if args.estop else 2 if args.stop else 0))
            port.flush()
            return
        decoder = Decoder()
        next_send = started = time.monotonic()
        total = 0
        try:
            while True:
                now = time.monotonic()
                if args.enable is not None:
                    if now >= started + args.enable:
                        break
                    if now >= next_send:
                        port.write(command(1, *values))
                        next_send += .02
                        if next_send <= now:
                            next_send = now + .02
                for sample in decoder.feed(port.read(port.in_waiting or 1)):
                    total += 1
                    if total % 10 == 1:
                        print("t={timestamp:.2f} active={start_flag} roll={roll:.3f} "
                              "pitch={pitch:.3f} yaw={yaw:.3f} v={vel_n:.3f} "
                              "L={L0_L:.3f} R={L0_R:.3f}".format(**sample), flush=True)
        except KeyboardInterrupt:
            pass
        finally:
            if args.enable is not None:
                port.write(command(2))
                port.flush()
            print(f"frames={total} bad={decoder.bad} rate={total/max(.001,time.monotonic()-started):.1f} Hz")


if __name__ == "__main__":
    main()
