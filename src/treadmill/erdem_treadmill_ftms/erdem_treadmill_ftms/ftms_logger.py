"""READ-ONLY FTMS logger of the lab treadmill (PC side, bleak).

Connects to the treadmill by name (default FS-B34A05), reads the supported speed / inclination ranges (0x2AD4,
0x2AD5), subscribes to Treadmill Data (0x2ACD), publishes /treadmill/state (erdem_treadmill_msgs/TreadmillState,
the same message as the simulator) and writes every notification to a raw timestamped CSV.  Reports the notification
rate every 10 s and reconnects when the link drops.

This version NEVER writes to the treadmill: no Fitness Machine Control Point (0x2AD9) writes, no write of any kind.
/treadmill/state is evaluation ground truth only: the estimator and controller never subscribe to it (guard tests).

Run with scripts/ftms_logger.sh (bleak lives in ~/erdem_jackal_ws/.venv_ftms):
  ftms_logger.sh [--name FS-B34A05] [--out ~/erdem_jackal_data/ftms] [--zenoh tcp/192.168.1.4:7447] [--no-ros]
"""
import argparse
import asyncio
import csv
import datetime
import math
import os
import threading
import time

from erdem_treadmill_ftms.ftms_parser import (
    FIELDS, FtmsParseError, INCLINE_RANGE, kmh_to_ms, parse_incline_range, parse_speed_range, parse_treadmill_data,
    SPEED_RANGE, TREADMILL_DATA)


class RosOut:
    """/treadmill/state publisher; rclpy spins in its own thread."""

    def __init__(self):
        import rclpy
        import rclpy.executors
        from erdem_treadmill_msgs.msg import TreadmillState
        rclpy.init()
        self.rclpy, self.Msg = rclpy, TreadmillState
        self.node = rclpy.create_node('treadmill_ftms')
        self.pub = self.node.create_publisher(TreadmillState, '/treadmill/state', 10)
        self.executor = rclpy.executors.SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def publish(self, d):
        if d['speed_kmh'] is None:
            return
        m = self.Msg()
        m.header.stamp = self.node.get_clock().now().to_msg()
        m.header.frame_id = 'treadmill'
        # FTMS reports the actual belt speed only; the console's target is unknown, so target = actual
        m.speed = m.speed_target = kmh_to_ms(d['speed_kmh'])
        inc = d['incline_pct'] if d['incline_pct'] is not None else 0.0
        m.incline = m.incline_target = inc
        m.incline_angle_deg = math.degrees(math.atan(inc / 100.0))
        self.pub.publish(m)

    def close(self):
        self.executor.shutdown()
        self.thread.join(timeout=2.0)
        self.node.destroy_node()
        if self.rclpy.ok():
            self.rclpy.shutdown()


class Logger:
    def __init__(self, args):
        self.a = args
        os.makedirs(args.out, exist_ok=True)
        stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
        self.path = os.path.join(args.out, f'ftms_{stamp}.csv')
        self.f = open(self.path, 'w', newline='')
        self.csv = csv.writer(self.f)
        self.csv.writerow(['t_wall', 't_mono', 'raw_hex'] + FIELDS)
        self.ros = None if args.no_ros else RosOut()
        self.count = 0
        self.window = (time.monotonic(), 0)
        self.last = None
        self.errors = 0

    def log(self, text):
        print(f'{datetime.datetime.now():%H:%M:%S} {text}', flush=True)

    def on_data(self, _char, data):
        t_wall, t_mono = time.time(), time.monotonic()
        try:
            d = parse_treadmill_data(data)
        except FtmsParseError as e:
            self.errors += 1
            self.csv.writerow([f'{t_wall:.6f}', f'{t_mono:.6f}', bytes(data).hex()] + ['PARSE_ERROR: ' + str(e)])
            return
        self.csv.writerow([f'{t_wall:.6f}', f'{t_mono:.6f}', bytes(data).hex()] + [d[k] for k in FIELDS])
        self.count += 1
        self.last = d
        if self.ros is not None:
            self.ros.publish(d)

    def report(self):
        t0, n0 = self.window
        now = time.monotonic()
        if now - t0 >= 10.0:
            rate = (self.count - n0) / (now - t0)
            d = self.last or {}
            self.log(f'{rate:.2f} notifications/s, total {self.count}, parse errors {self.errors}; last: speed '
                     f'{d.get("speed_kmh")} km/h, incline {d.get("incline_pct")} %, flags 0x{d.get("flags", 0):04X}')
            self.window = (now, self.count)
            self.f.flush()

    async def session(self):
        from bleak import BleakClient, BleakScanner
        self.log(f'scanning for {self.a.name} ...')
        dev = await BleakScanner.find_device_by_name(self.a.name, timeout=self.a.scan_timeout)
        if dev is None:
            self.log('not found')
            return
        gone = asyncio.Event()
        async with BleakClient(dev, disconnected_callback=lambda _c: gone.set()) as client:
            self.log(f'connected to {dev.address}')
            for uuid, parse, what in ((SPEED_RANGE, parse_speed_range, 'speed range km/h'),
                                      (INCLINE_RANGE, parse_incline_range, 'inclination range %')):
                try:
                    raw = await client.read_gatt_char(uuid)
                    self.log(f'{what} (min, max, increment): {tuple(round(v, 3) for v in parse(raw))}  raw {bytes(raw).hex()}')
                except Exception as e:               # optional characteristics
                    self.log(f'{what}: not readable ({e})')
            await client.start_notify(TREADMILL_DATA, self.on_data)
            self.log(f'subscribed to Treadmill Data; writing {self.path}')
            while not gone.is_set():
                await asyncio.sleep(0.5)
                self.report()
            self.log('disconnected')

    async def run(self):
        backoff = 2.0
        while True:
            t = time.monotonic()
            try:
                await self.session()
            except Exception as e:                   # BLE errors: log and reconnect
                self.log(f'BLE error: {e!r}')
            if time.monotonic() - t > 30.0:
                backoff = 2.0                        # the session ran for a while: reconnect quickly
            self.log(f'reconnecting in {backoff:.0f} s')
            await asyncio.sleep(backoff)
            backoff = min(30.0, backoff * 2)

    def close(self):
        self.f.close()
        if self.ros is not None:
            self.ros.close()
        self.log(f'{self.count} notifications in {self.path}')


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--name', default='FS-B34A05')
    ap.add_argument('--out', default=os.path.expanduser('~/erdem_jackal_data/ftms'))
    ap.add_argument('--scan-timeout', type=float, default=20.0)
    ap.add_argument('--no-ros', action='store_true', help='CSV only, no /treadmill/state')
    a = ap.parse_args()
    lg = Logger(a)
    try:
        asyncio.run(lg.run())
    except KeyboardInterrupt:
        pass
    finally:
        lg.close()


if __name__ == '__main__':
    main()
