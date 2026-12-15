"""ROS 2 -> ESP32 serial bridge (runs on the Pi).

Sends single-character drive commands over USB serial:
  w forward   s back   a left   d right   x stop

Subscribes
  rover/cmd   std_msgs/String       'w' | 's' | 'a' | 'd' | 'x'
  cmd_vel     geometry_msgs/Twist   mapped to the same letters (works with teleop_twist_keyboard)
  tof/obstacle_detected, tof/cliff_detected (std_msgs/Bool)  only if use_tof_safety:
    forward ('w') is blocked / stopped while either is true, or while no ToF update has
    arrived for tof_timeout_s (fail-safe). Backing up and turning stay allowed.
Publishes
  rover/sent        std_msgs/String  every command actually written to the ESP32
  rover/esp32_rx    std_msgs/String  '#' status lines the ESP32 prints (for debugging)
  imu               sensor_msgs/Imu  parsed from the firmware's CSV stream
                    (t_ms,ax_mg,ay_mg,az_mg,gx_dps,gy_dps,gz_dps,temp_C,yaw_deg[,read_errors])
                    With imu_auto_level the board may be mounted at any tilt: gravity is measured
                    while the rover stands still at startup and the gyro + accel are rotated so z
                    points up. Nothing is published on imu until that is done (about 1 s at rest).
  imu/read_errors   diagnostic_msgs/DiagnosticStatus, once a second: failed IMU reads counted by the
                    firmware and all-zero samples dropped here (firmware without the 10th CSV field
                    sends a failed read as zeros). Level WARN above 1 % of samples over 10 s.
Safety
  - sends 'x' if no command arrives for watchdog_s (e.g. laptop Wi-Fi drops)
  - sends 'x' on shutdown
"""
import math
import os
import time
from collections import deque

import rclpy
import serial
from diagnostic_msgs.msg import DiagnosticStatus, KeyValue
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, String

VALID = {'w', 's', 'a', 'd', 'x'}
NAMES = {'w': 'FORWARD', 's': 'BACK', 'a': 'LEFT', 'd': 'RIGHT', 'x': 'STOP'}


def level_rotation(up):
    """3x3 rotation (row tuples) that takes the vector `up` (gravity reaction, IMU frame) to +z."""
    n = math.sqrt(sum(v * v for v in up))
    x, y, z = (v / n for v in up)
    if z < -0.999999:                       # exactly upside down: half turn about x
        return ((1.0, 0.0, 0.0), (0.0, -1.0, 0.0), (0.0, 0.0, -1.0))
    k = 1.0 / (1.0 + z)                     # shortest rotation, so heading is left alone
    return ((1.0 - k * x * x, -k * x * y, -x),
            (-k * x * y, 1.0 - k * y * y, -y),
            (x, y, z))


def rotate(R, v):
    return tuple(sum(r * c for r, c in zip(row, v)) for row in R)


class ImuErrorStats:
    """Failed IMU reads: running totals, and the rate over the last `window` one-second steps."""

    def __init__(self, window=10):
        self.good = 0             # usable samples
        self.zeros = 0            # all-zero samples dropped here (old firmware)
        self.fw_count = None      # the firmware's own running count, None = not reported
        self.fw_t = 0.0           # ESP32 clock (ms) at that count
        self.fw_seen = 0          # firmware errors since this node started
        self.history = deque([(0, 0)], maxlen=window + 1)

    def firmware(self, t_ms, count):
        if self.fw_count is not None:
            if count >= self.fw_count:
                self.fw_seen += count - self.fw_count
            elif t_ms < self.fw_t:        # ESP32 rebooted: it counts from 0 again
                self.fw_seen += count
            else:                         # a mangled line, not a real count
                return
        self.fw_count, self.fw_t = count, t_ms

    def step(self):
        """Call once a second. Returns (errors, reads) over the window."""
        self.history.append((self.good, self.zeros + self.fw_seen))
        good = self.history[-1][0] - self.history[0][0]
        bad = self.history[-1][1] - self.history[0][1]
        return bad, good + bad


class Esp32Bridge(Node):
    def __init__(self):
        super().__init__('esp32_bridge')
        p = lambda n, d: self.declare_parameter(n, d).value  # noqa: E731
        # /dev/rover_esp32 follows the physical USB port (udev rule from setup_serial_ports);
        # ttyUSB numbers swap between the ESP32 and the lidar when the USB devices re-enumerate.
        self.port = p('port', '/dev/rover_esp32' if os.path.exists('/dev/rover_esp32')
                      else '/dev/ttyUSB0')
        self.baud = p('baud', 115200)
        self.eol = p('line_ending', '\\n').encode().decode('unicode_escape')
        self.watchdog_s = p('watchdog_s', 0.5)
        self.reset_on_open = p('reset_on_open', False)
        self.use_safety = p('use_tof_safety', True)
        self.tof_timeout_s = p('tof_timeout_s', 1.0)   # no ToF data this long = unsafe
        self.deadband = p('cmd_vel_deadband', 0.05)
        self.imu_frame = p('imu_frame', 'imu_link')
        self.imu_auto_level = p('imu_auto_level', True)
        self.imu_R = None         # IMU board -> level rotation, measured at rest
        self.level_buf = []
        self.imu_stats = ImuErrorStats()
        self.drive_pwm = int(p('drive_pwm', 0))   # 0 = keep the firmware default (200)
        self.fw_watchdog_ms = int(p('esp32_watchdog_ms', 1000))   # ESP32 stops by itself; 0 = off
        self.heartbeat_s = p('heartbeat_s', 0.3)
        self.last_write = 0.0
        self.last_rx_line = ''
        self.last_good_rx = time.monotonic()   # last readable line from the ESP32
        self.garbled_bytes = 0                 # bytes received since then

        self.ser = None
        self.rx_buf = b''
        self.sent = None          # last char written
        self.last_cmd_time = 0.0
        self.obstacle = self.cliff = False
        self.last_tof = 0.0

        self.pub_sent = self.create_publisher(String, 'rover/sent', 10)
        self.pub_rx = self.create_publisher(String, 'rover/esp32_rx', 10)
        self.pub_imu = self.create_publisher(Imu, 'imu', 50)
        self.pub_imu_err = self.create_publisher(DiagnosticStatus, 'imu/read_errors', 10)
        self.create_subscription(String, 'rover/cmd', self._on_char, 10)
        self.create_subscription(Twist, 'cmd_vel', self._on_twist, 10)
        if self.use_safety:
            self.create_subscription(Bool, 'tof/obstacle_detected', self._on_obstacle, 10)
            self.create_subscription(Bool, 'tof/cliff_detected', self._on_cliff, 10)

        self._open()
        self.create_timer(0.05, self._tick)
        self.create_timer(1.0, self._report_imu_errors)
        self.get_logger().info(
            f'Listening on rover/cmd and cmd_vel -> {self.port} @ {self.baud} '
            f'(watchdog {self.watchdog_s}s, ToF safety {"on" if self.use_safety else "off"})')

    # ------------------------------------------------------------------ serial
    def _open(self):
        try:
            s = serial.Serial()
            s.port, s.baudrate, s.timeout, s.write_timeout = self.port, self.baud, 0, 0.2
            if self.reset_on_open:
                # Toggling DTR/RTS on open triggers the ESP32 auto-reset circuit (reboot +
                # ~22 s IMU calibration). Left untouched, the port opens without a reboot.
                s.dtr = False
                s.rts = False
            s.open()
            self.ser = s
            self.sent = None
            self.rx_buf = b''
            self.last_good_rx, self.garbled_bytes = time.monotonic(), 0
            self.get_logger().info(f'Opened {self.port}')
            self._send_setup()
        except (serial.SerialException, OSError) as e:
            self.ser = None
            self.get_logger().error(f'Cannot open {self.port}: {e} (retrying)',
                                    throttle_duration_sec=5.0)

    def _send_setup(self):
        # Settings the firmware forgets when it reboots:
        #  - 'v': speed used by w/a/s/d
        #  - 'wd': the ESP32 stops the motors by itself if no motor command arrives in time.
        #    The bridge re-sends the current command every heartbeat_s, so if the Pi, this node
        #    or the USB link dies, the rover stops within esp32_watchdog_ms.
        if self.ser is None:
            return
        try:
            if self.drive_pwm > 0:
                self.ser.write(f'\nv {max(0, min(255, self.drive_pwm))}\n'.encode())
            self.ser.write(f'\nwd {max(0, self.fw_watchdog_ms)}\n'.encode())
        except (serial.SerialException, OSError):
            pass

    def _write(self, c):
        if self.ser is None:
            return
        try:
            # Leading newline: the ESP32 then treats any line noise already in its buffer as a
            # separate (rejected) line instead of gluing it onto this command. Empty lines are
            # ignored by the firmware.
            self.ser.write(('\n' + c + self.eol).encode())
        except (serial.SerialException, OSError) as e:
            self.get_logger().error(f'Serial write failed: {e}')
            self._close()
            return
        if c != self.sent:
            self.get_logger().info(f'-> {c} ({NAMES[c]})')
        self.sent = c
        self.last_write = time.monotonic()
        try:
            self.pub_sent.publish(String(data=c))
        except Exception:   # during Ctrl-C shutdown the ROS context is already gone
            pass

    def _close(self):
        try:
            if self.ser:
                self.ser.close()
        except Exception:
            pass
        self.ser = None

    # ------------------------------------------------------------------ ToF safety
    def _on_obstacle(self, m):
        self.obstacle, self.last_tof = m.data, time.monotonic()
        self._stop_if_unsafe()

    def _on_cliff(self, m):
        self.cliff, self.last_tof = m.data, time.monotonic()
        self._stop_if_unsafe()

    def _stop_if_unsafe(self):
        """Cancel an active forward command."""
        if self.ser is None:      # link down: the ESP32's own watchdog stops the motors
            return
        hazard = self._hazard() if self.sent == 'w' else None
        if hazard:
            self._write('x')      # before logging: every ms counts
            self.get_logger().warn(f'{hazard} - stopping')

    def _hazard(self):
        """Why forward driving is unsafe right now, or None."""
        if not self.use_safety:
            return None
        if time.monotonic() - self.last_tof > self.tof_timeout_s:
            return 'no ToF data'
        if self.cliff:
            return 'cliff'
        if self.obstacle:
            return 'obstacle'
        return None

    # ------------------------------------------------------------------ commands
    def _command(self, c):
        self.last_cmd_time = time.monotonic()
        hazard = self._hazard() if c == 'w' else None
        if hazard:
            self.get_logger().warn(f'Forward blocked: {hazard}', throttle_duration_sec=1.0)
            c = 'x'
        if c != self.sent:   # ESP32 keeps doing the last command, so only send changes
            self._write(c)

    def _on_char(self, msg):
        c = msg.data.strip().lower()[:1]
        if c in VALID:
            self._command(c)
        else:
            self.get_logger().warn(f'Ignoring unknown command "{msg.data}"')

    def _on_twist(self, msg):
        lin, ang = msg.linear.x, msg.angular.z
        if max(abs(lin), abs(ang)) < self.deadband:
            c = 'x'
        elif abs(ang) > abs(lin):
            c = 'a' if ang > 0 else 'd'
        else:
            c = 'w' if lin > 0 else 's'
        self._command(c)

    def _tick(self):
        if self.ser is None:
            self._open()
            return
        # watchdog
        if (self.watchdog_s > 0 and self.sent not in (None, 'x')
                and time.monotonic() - self.last_cmd_time > self.watchdog_s):
            self.get_logger().warn('No commands received - stopping (watchdog)')
            self._write('x')
        # safety while already driving forward (the flags also do this as soon as they arrive;
        # here it catches a silent ToF node)
        self._stop_if_unsafe()
        # heartbeat: keep the ESP32 watchdog fed while moving
        if (self.fw_watchdog_ms > 0 and self.sent in ('w', 's', 'a', 'd')
                and time.monotonic() - self.last_write > self.heartbeat_s):
            self._write(self.sent)
        # read anything the ESP32 prints
        try:
            # Drain everything waiting: the IMU stream (~100 lines/s, ~5.5 kB/s) outruns a fixed
            # 256 bytes per 50 ms tick, and an overflowing tty buffer drops bytes mid-line.
            data = self.ser.read(max(1, self.ser.in_waiting))
        except (serial.SerialException, OSError) as e:
            self.get_logger().error(f'Serial read failed: {e}')
            self._close()
            return
        if data:
            self.garbled_bytes += len(data)
            self.rx_buf += data
            *lines, self.rx_buf = self.rx_buf.split(b'\n')
            self.rx_buf = self.rx_buf[-1024:]   # garbage with no newlines must not pile up
            for line in lines:
                text = line.decode(errors='replace').strip()
                if not text or not text.isprintable():
                    continue
                self.last_good_rx, self.garbled_bytes = time.monotonic(), 0
                if text[0].isdigit():
                    self._publish_imu(text)      # CSV IMU sample - don't log
                else:
                    if text != self.last_rx_line:       # heartbeat re-sends repeat the same ack
                        self.get_logger().info(f'ESP32: {text}')
                        self.pub_rx.publish(String(data=text))
                    self.last_rx_line = text
                    if 'calibration complete' in text or 'IMU init failed' in text:
                        self._send_setup()   # ESP32 rebooted: restore speed + watchdog

        self._check_garbled()

    def _check_garbled(self):
        # Data arriving but no readable line: the CP2102's baud rate is wrong. Seen after USB
        # re-enumerations during undervoltage, when the chip's set-baud request timed out
        # (kernel: 'cp210x ... failed set request ... -110'). Re-sending the baud rate fixes it.
        if self.garbled_bytes > 2000 and time.monotonic() - self.last_good_rx > 2.0:
            self.get_logger().warn(f'ESP32 output is garbled - re-applying {self.baud} baud')
            try:
                self.ser.baudrate = 9600
                self.ser.baudrate = self.baud
                self.ser.reset_input_buffer()
            except (serial.SerialException, OSError) as e:
                self.get_logger().error(f'Re-applying baud failed: {e}')
                self._close()
                return
            self.rx_buf = b''
            self.last_good_rx, self.garbled_bytes = time.monotonic(), 0
            self.sent = None          # resend the current command and the setup
            self._send_setup()

    def _level_imu(self, acc, gyro, samples=100):
        """Collect gravity while standing still. True once the mounting tilt is known.

        Stillness is judged on the whole window, never on one sample: at rest this gyro's noise
        alone averages 0.05 rad/s, so a per-sample limit near that never sees 1 s of "still".
        """
        if self.sent not in (None, 'x'):
            self.level_buf.clear()
            return False
        self.level_buf.append((*acc, *gyro))
        if len(self.level_buf) < samples:
            return False
        cols = list(zip(*self.level_buf))
        mean = [sum(c) / len(c) for c in cols]
        sd = [math.sqrt(sum((v - m) ** 2 for v in c) / len(c)) for c, m in zip(cols, mean)]
        self.level_buf.clear()
        up, g = mean[:3], math.hypot(*mean[:3])
        problem = None
        if math.hypot(*mean[3:]) > 0.1 or max(sd[3:]) > 0.15 or max(sd[:3]) > 0.6:
            problem = 'the rover is moving or shaking'
        elif abs(g - 9.81) > 0.7:
            problem = f'the accelerometer reads {g:.1f} m/s2 instead of 9.8'
        if problem:
            self.get_logger().warn(
                f'IMU not in use yet, its mounting tilt is unknown: {problem} (turning '
                f'{math.hypot(*mean[3:]):.2f} rad/s, shake {max(sd[:3]):.2f} m/s2). '
                'Leave the rover still for 1 s', throttle_duration_sec=5.0)
            return False
        self.imu_R = level_rotation(up)
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, up[2] / g))))
        self.get_logger().info(f'IMU board is tilted {tilt:.1f} deg from level - compensating')
        return True

    def _report_imu_errors(self):
        st = self.imu_stats
        bad, reads = st.step()
        rate = 100.0 * bad / reads if reads else 0.0
        high = rate > 1.0 and reads >= 100      # under 1 s of data, one error is already > 1 %
        fw = 'not reported (old firmware)' if st.fw_count is None else str(st.fw_count)
        if high:
            self.get_logger().warn(
                f'IMU: {rate:.1f} % of reads failed in the last 10 s ({bad} of {reads}). '
                'Motor noise on the I2C wires?', throttle_duration_sec=10.0)
        level = DiagnosticStatus.WARN if high else DiagnosticStatus.OK
        text = f'{rate:.1f} % of reads failed in the last 10 s'
        if reads == 0:      # calibrating (~20 s after an ESP32 reboot), unplugged or a dead I2C bus
            level, text = DiagnosticStatus.STALE, 'no IMU data in the last 10 s'
        self.pub_imu_err.publish(DiagnosticStatus(
            level=level, name='imu read errors', hardware_id='ICM-20948', message=text,
            values=[KeyValue(key='firmware_read_errors', value=fw),
                    KeyValue(key='zero_samples_dropped', value=str(st.zeros)),
                    KeyValue(key='good_samples', value=str(st.good)),
                    KeyValue(key='error_rate_percent_10s', value=f'{rate:.2f}')]))

    def _publish_imu(self, text):
        try:
            t_ms, ax, ay, az, gx, gy, gz, _, yaw, *extra = (float(v) for v in text.split(','))
        except ValueError:
            return
        if len(extra) > 1:
            return
        if extra:
            self.imu_stats.firmware(t_ms, int(extra[0]))
        if ax == ay == az == 0.0:     # failed I2C read: a working accelerometer always sees gravity
            self.imu_stats.zeros += 1
            return
        self.imu_stats.good += 1
        m = Imu()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = self.imu_frame
        g = 9.80665e-3   # mg -> m/s^2
        d = math.pi / 180.0
        acc, gyro = (ax * g, ay * g, az * g), (gx * d, gy * d, gz * d)
        if self.imu_auto_level:
            if self.imu_R is None and not self._level_imu(acc, gyro):
                return
            acc, gyro = rotate(self.imu_R, acc), rotate(self.imu_R, gyro)
        m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = acc
        m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = gyro
        y = yaw * d      # integrated yaw only; roll/pitch unknown
        m.orientation.z, m.orientation.w = math.sin(y / 2), math.cos(y / 2)
        m.orientation_covariance = [1e3, 0.0, 0.0, 0.0, 1e3, 0.0, 0.0, 0.0, 0.05]
        m.angular_velocity_covariance[8] = 2.5e-4
        m.linear_acceleration_covariance[0] = m.linear_acceleration_covariance[4] = 0.05
        self.pub_imu.publish(m)

    def stop(self):
        if self.ser:
            self._write('x')
            self._close()


def main(args=None):
    rclpy.init(args=args)
    node = Esp32Bridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
