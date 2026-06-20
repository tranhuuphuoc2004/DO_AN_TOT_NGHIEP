#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import time
import math
import serial
import threading
import re

import rclpy
from rclpy.node import Node

from std_msgs.msg import Float32MultiArray, String


class ControlUartNode(Node):
    def __init__(self):
        super().__init__('control_uart_node')

        # ============================================================
        # UART CONFIG
        # ============================================================
        self.uart_port = '/dev/ttyUSB0'
        self.baudrate = 115200

        # Nếu /dev/ttyUSB0 hay bị đổi, có thể dùng đường ổn định này:
        # self.uart_port = '/dev/serial/by-path/platform-xhci-hcd.0-usb-0:2:1.0-port0'

        # ============================================================
        # ESP32 PROTOCOL
        # ============================================================
        # Pi -> ESP32:
        #   RUN
        #   CMD,left,right
        #
        # ESP32 -> Pi:
        #   ENC,left,right
        #
        # Speed:
        #   -255..255
        #   âm = tiến
        #   0 = dừng
        #   dương = lùi

        self.control_period = 0.05  # 20 Hz

        # ============================================================
        # ROBOT CONFIG
        # ============================================================
        self.encoder_max = 32000
        self.encoder_ppr = 280
        self.wheel_radius_m = 0.033

        self.wheel_circumference_m = 2.0 * math.pi * self.wheel_radius_m
        self.meter_per_pulse = self.wheel_circumference_m / self.encoder_ppr

        # ============================================================
        # TRACKING CONFIG
        # ============================================================
        self.tracking_topic = '/target_tracking'

        # Nới depth để test dễ hơn
        self.min_depth_valid = 400
        self.max_depth_valid = 2000

        # Khoảng cách muốn giữ target
        self.target_depth_mm = 1000

        # Vùng chết để robot không rung
        self.deadzone_x = 45
        self.deadzone_depth = 100

        # Hệ số điều khiển
        self.k_depth = 0.25
        self.k_turn = 0.45

        # Giới hạn tốc độ ban đầu
        self.max_speed = 130

        # Tốc độ tối thiểu để motor thắng ma sát
        self.min_active_speed = 25

        # Timeout dữ liệu tracking
        self.tracking_timeout = 0.5

        # Không dừng vì lost quá sớm
        self.max_lost_count_allow = 90

        # ============================================================
        # STATE
        # ============================================================
        self.system_running = False
        self.last_run_send_time = 0.0
        self.last_encoder_time = 0.0

        self.locked = 0
        self.error_x = 0.0
        self.error_y = 0.0
        self.depth_mm = 0.0
        self.lost_count = 999
        self.mode_id = 0

        self.last_tracking_time = 0.0

        self.enc_left = 0
        self.enc_right = 0
        self.prev_enc_left = None
        self.prev_enc_right = None

        self.delta_left = 0
        self.delta_right = 0

        self.left_distance_m = 0.0
        self.right_distance_m = 0.0

        self.left_speed_cmd = 0
        self.right_speed_cmd = 0

        self.rx_buffer = ''
        self.uart_lock = threading.Lock()

        self.last_info_log_time = 0.0
        self.last_unknown_line = ''
        self.last_unknown_log_time = 0.0

        # ============================================================
        # UART OPEN
        # ============================================================
        self.ser = None

        try:
            self.ser = serial.Serial(
                port=self.uart_port,
                baudrate=self.baudrate,
                timeout=0.01
            )

            time.sleep(1.0)

            self.get_logger().info(
                f'UART opened: {self.uart_port}, baudrate={self.baudrate}'
            )

        except Exception as e:
            self.get_logger().error(f'Cannot open UART {self.uart_port}: {e}')
            self.ser = None

        self.uart_thread = threading.Thread(
            target=self.uart_read_loop,
            daemon=True
        )
        self.uart_thread.start()

        # ============================================================
        # ROS SUB/PUB
        # ============================================================
        self.create_subscription(
            Float32MultiArray,
            self.tracking_topic,
            self.tracking_callback,
            10
        )

        self.pub_debug = self.create_publisher(
            String,
            '/control_debug',
            10
        )

        self.timer = self.create_timer(
            self.control_period,
            self.control_loop
        )

        self.get_logger().info('Control UART node started')
        self.get_logger().info(
            f'Encoder: {self.encoder_ppr} pulse/rev, '
            f'wheel radius={self.wheel_radius_m} m, '
            f'1 pulse={self.meter_per_pulse * 1000.0:.3f} mm'
        )

    # ============================================================
    # ROS CALLBACK
    # ============================================================
    def tracking_callback(self, msg):
        """
        Nhận từ YOLO node:
        /target_tracking
        [locked, error_x, error_y, depth_mm, lost_count, mode_id]
        """

        if len(msg.data) < 4:
            return

        self.locked = int(msg.data[0])
        self.error_x = float(msg.data[1])
        self.error_y = float(msg.data[2])
        self.depth_mm = float(msg.data[3])

        if len(msg.data) >= 5:
            self.lost_count = int(msg.data[4])
        else:
            self.lost_count = 0

        if len(msg.data) >= 6:
            self.mode_id = int(msg.data[5])
        else:
            self.mode_id = 0

        self.last_tracking_time = time.time()

    # ============================================================
    # UART READ
    # ============================================================
    def uart_read_loop(self):
        while rclpy.ok():
            if self.ser is None:
                time.sleep(0.05)
                continue

            try:
                data = self.ser.read(128)

                if data:
                    text = data.decode('utf-8', errors='ignore')

                    for ch in text:
                        if ch == '\n' or ch == '\r':
                            line = self.rx_buffer.strip()
                            self.rx_buffer = ''

                            if line:
                                self.handle_uart_line(line)

                        else:
                            self.rx_buffer += ch

                            if len(self.rx_buffer) > 120:
                                self.rx_buffer = ''

                else:
                    time.sleep(0.002)

            except Exception as e:
                self.get_logger().warn(f'UART read error: {e}')
                time.sleep(0.05)

    def handle_uart_line(self, line):
        line = line.strip()
        line_upper = line.upper()

        if line_upper in ['BOOT', 'SYSTEM READY', 'ENTER MANUAL MODE']:
            self.get_logger().info(f'ESP32: {line}')
            return

        if line_upper.startswith('AP IP:'):
            self.get_logger().info(f'ESP32: {line}')
            return

        if line_upper == 'RUN':
            self.system_running = True
            self.get_logger().info('ESP32 reports RUNNING')
            return

        matches = re.findall(r'ENC,(-?\d+),(-?\d+)', line_upper)

        if matches:
            left_str, right_str = matches[-1]
            left = int(left_str)
            right = int(right_str)

            self.system_running = True
            self.last_encoder_time = time.time()
            self.update_encoder(left, right)
            return

        if 'READY' in line_upper or 'RUNNING' in lineupper:
            self.get_logger().info(f'ESP32: {line}')
            return

        now = time.time()
        if line != self.last_unknown_line or now - self.last_unknown_log_time > 1.0:
            self.get_logger().warn(f'Unknown UART line: {line}')
            self.last_unknown_line = line
            self.last_unknown_log_time = now

    def update_encoder(self, left, right):
        if left < 0 or left > self.encoder_max:
            self.get_logger().warn(f'Left encoder out of range: {left}')
            return

        if right < 0 or right > self.encoder_max:
            self.get_logger().warn(f'Right encoder out of range: {right}')
            return

        self.enc_left = left
        self.enc_right = right

        if self.prev_enc_left is None:
            self.prev_enc_left = left
            self.prev_enc_right = right
            return

        self.delta_left = self.encoder_delta(self.prev_enc_left, left)
        self.delta_right = self.encoder_delta(self.prev_enc_right, right)

        self.prev_enc_left = left
        self.prev_enc_right = right

        self.left_distance_m += self.delta_left * self.meter_per_pulse
        self.right_distance_m += self.delta_right * self.meter_per_pulse

    def encoder_delta(self, old, new):
        max_count = self.encoder_max
        diff = new - old

        if diff > max_count / 2:
            diff -= max_count

        elif diff < -max_count / 2:
            diff += max_count

        return diff

    # ============================================================
    # CONTROL UTILS
    # ============================================================
    def clamp(self, value, min_value, max_value):
        if value < min_value:
            return min_value

        if value > max_value:
            return max_value

        return value

    def apply_min_speed(self, value):
        if value == 0:
            return 0

        if abs(value) < self.min_active_speed:
            if value > 0:
                return self.min_active_speed
            else:
                return -self.min_active_speed

        return value

    # ============================================================
    # SEND TO ESP32
    # ============================================================
    def send_run(self):
        now = time.time()

        if now - self.last_run_send_time < 0.5:
            return

        if self.ser is not None:
            try:
                with self.uart_lock:
                    self.ser.write(b'RUN\n')

                self.last_run_send_time = now
                self.get_logger().info('Send to ESP32: RUN')

            except Exception as e:
                self.get_logger().warn(f'Send RUN error: {e}')

    def send_cmd(self, left, right):
        """
        Format gửi:
            CMD,left,right
        """

        left = int(self.clamp(left, -255, 255))
        right = int(self.clamp(right, -255, 255))

        cmd = f'CMD,{left},{right}\n'

        if self.ser is not None:
            try:
                with self.uart_lock:
                    self.ser.write(cmd.encode('utf-8'))

            except Exception as e:
                self.get_logger().warn(f'UART write error: {e}')

        self.left_speed_cmd = left
        self.right_speed_cmd = right

        return cmd.strip()

    # ============================================================
    # CONTROL
    # ============================================================
    def compute_control(self):
        now = time.time()

        if not self.system_running:
            self.send_run()
            self.system_running = True

        if now - self.last_tracking_time > self.tracking_timeout:
            return 0, 0, 'STOP_TRACK_TIMEOUT'

        if self.locked == 0:
            return 0, 0, 'STOP_NO_TARGET'

        if self.lost_count > self.max_lost_count_allow:
            return 0, 0, 'STOP_LOST_TARGET'

        depth_valid = (
            self.depth_mm >= self.min_depth_valid and
            self.depth_mm <= self.max_depth_valid
        )

        # ========================================================
        # TURN CONTROL
        # ========================================================
        turn = 0

        if abs(self.error_x) > self.deadzone_x:
            turn = int(self.k_turn * self.error_x)

        turn = int(self.clamp(turn, -90, 90))

        # ========================================================
        # FORWARD CONTROL
        # ========================================================
        forward = 0

        if depth_valid:
            depth_error = self.depth_mm - self.target_depth_mm

            if abs(depth_error) > self.deadzone_depth:
                # Âm là tiến, dương là lùi
                forward = int(-self.k_depth * depth_error)

        else:
            forward = 0

        forward = int(self.clamp(forward, -self.max_speed, self.max_speed))

        # ========================================================
        # DIFFERENTIAL MIXING
        # ========================================================
        left = forward - turn
        right = forward + turn

        left = int(self.clamp(left, -self.max_speed, self.max_speed))
        right = int(self.clamp(right, -self.max_speed, self.max_speed))

        if abs(left) < 8:
            left = 0

        if abs(right) < 8:
            right = 0

        left = self.apply_min_speed(left)
        right = self.apply_min_speed(right)

        if depth_valid:
            state = 'TRACKING'
        else:
            state = 'TRACKING_NO_DEPTH'

        return left, right, state

    def control_loop(self):
        # Lấy giá trị tính toán theo logic cũ
        raw_left, raw_right, state = self.compute_control()

        # ============================================================
        # ĐẢO CHIỀU ĐỘNG CƠ TẠI ĐÂY
        # Khắc phục lỗi phần cứng bị ngược chiều tiến/lùi/rẽ
        # ============================================================
        send_left = -raw_left
        send_right = -raw_right

        # Xuất lệnh đã đảo dấu xuống ESP32
        cmd = self.send_cmd(send_left, send_right)

        debug = String()
        debug.data = (
            f'{state} | '
            f'RAW_CMD left={raw_left} right={raw_right} | '
            f'SEND_CMD left={send_left} right={send_right} | '
            f'run={self.system_running}, '
            f'locked={self.locked}, '
            f'mode={self.mode_id}, '
            f'err_x={self.error_x:.1f}, '
            f'depth={self.depth_mm:.1f}mm, '
            f'lost={self.lost_count}, '
            f'encL={self.enc_left}, encR={self.enc_right}, '
            f'dL={self.delta_left}, dR={self.delta_right}, '
            f'distL={self.left_distance_m:.3f}m, '
            f'distR={self.right_distance_m:.3f}m, '
            f'cmd={cmd}'
        )

        self.pub_debug.publish(debug)

        now = time.time()
        # Giới hạn in log 4 lần/giây (0.25s) để terminal không bị tràn chữ
        if now - self.last_info_log_time > 0.25:
            self.get_logger().info(f'RAW_CMD left={raw_left} right={raw_right} | SEND_CMD left={send_left} right={send_right}')
            self.get_logger().info(debug.data)
            self.last_info_log_time = now

    def stop_robot(self):
        # Gửi 0 thì đảo dấu vẫn là 0
        self.send_cmd(0, 0)


def main(args=None):
    rclpy.init(args=args)

    node = ControlUartNode()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        try:
            node.stop_robot()
            time.sleep(0.05)
            node.stop_robot()

        except Exception:
            pass

        if node.ser is not None:
            node.ser.close()

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()