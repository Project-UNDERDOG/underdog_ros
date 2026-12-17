"""
Take the joint angles and send them to the Pico that's controlling the motors over serial.
"""

from rclpy.node import Node
import serial
from serial.tools import list_ports
from cobs import cobs
from underdog_interfaces.msg import ServoAnglesSet, ServoAngles
import struct
import rclpy

class JointAngleSender(Node):
    def __init__(self):
        super().__init__('joint_angle_sender')
        # detect the serial port for the Pico
        self.serial_port = self.detect_serial_port()

        # set up the serial connection
        self.ser = serial.Serial(self.serial_port, 115200, timeout=1)
        if not self.ser.is_open:
            raise RuntimeError(f"Failed to open serial port {self.serial_port}")

        self.rx_timer = self.create_timer(0.1, self.receive_serial_data)
        self.tx_sub = self.create_subscription(ServoAnglesSet, 'servo_angles_set', self.on_servo_angles, 10)
        self.current_pulse_widths = [1500] * 12  # initialize with mid-range pulse widths
        self.serial_recovery_timer = self.create_timer(1.0, self.check_serial_connection)

        self.last_voltage_time = self.get_clock().now()

    def check_serial_connection(self):
        if not self.ser.is_open:
            self.get_logger().error(f"Serial port {self.serial_port} is closed. Attempting to reopen.")
            try:
                self.serial_port = self.detect_serial_port()
                self.ser = serial.Serial(self.serial_port, 115200, timeout=1)
                if self.ser.is_open:
                    self.get_logger().info(f"Successfully reopened serial port {self.serial_port}")
                else:
                    self.get_logger().error(f"Failed to reopen serial port {self.serial_port}")
            except Exception as e:
                self.get_logger().error(f"Exception while trying to reopen serial port: {e}")

    def detect_serial_port(self):
        # detect the serial port for the pico by checking for VID 0x2E8A and PID 0x000A
        ports = list_ports.comports()
        for port in ports:
            if port.vid == 0x2E8A and port.pid == 0x000A:
                return port.device
        raise RuntimeError(f"Could not find the serial port for the Pico (from {[(port.device, port.vid, port.pid) for port in ports]})")

    # PACKET FORMATS:
    # TX:
    # [0-23]: 12x uint16_t pulse widths (little-endian) order: 4x (hip, thigh, calf) in order FL, FR, BL, BR
    # [24]: flags byte (bit 0: voltage read request, others: reserved)
    # [25-26]: uint16_t CRC checksum (little-endian)
    # RX: [0-1]: uint16_t voltage (little-endian)
    def on_servo_angles(self, msg: ServoAnglesSet):
        # self.get_logger().info(f"Received {len(msg.servo_angles_list)} legs worth of servo angles")
        PKT_OFFSETS = [ServoAngles.FRONT_LEFT, ServoAngles.FRONT_RIGHT, ServoAngles.BACK_LEFT, ServoAngles.BACK_RIGHT]
        for leg_angles in msg.servo_angles_list:
            leg_index = leg_angles.leg_id
            if leg_index <= 0 or leg_index > 4:
                self.get_logger().error(f"Invalid leg index: {leg_index}")
                continue
            offset = PKT_OFFSETS.index(leg_index)
            # self.get_logger().info(f"Leg {leg_index} requesting calf angle {leg_angles.calf_servo_angle}, pulse width {self.angle_to_pulse_width(leg_angles.calf_servo_angle)}")
            self.current_pulse_widths[offset*3 + 0] = self.angle_to_pulse_width(leg_angles.hip_servo_angle)
            self.current_pulse_widths[offset*3 + 1] = self.angle_to_pulse_width(leg_angles.thigh_servo_angle)
            self.current_pulse_widths[offset*3 + 2] = self.angle_to_pulse_width(leg_angles.calf_servo_angle)
        # pack the pulse widths into a byte array
        data = bytearray()
        for pw in self.current_pulse_widths:
            data += struct.pack('<H', pw)

        flags = 0
        # add flags request voltage bit every 500 ms
        if (self.get_clock().now() - self.last_voltage_time).nanoseconds > 500e6:
            self.last_voltage_time = self.get_clock().now()
            flags = 1 
        data.append(flags)

        # calculate CRC16 checksum
        crc = self.calculate_crc16(data)
        data += struct.pack('<H', crc)

        # encode with COBS
        encoded_data = cobs.encode(data) + b'\x00'

        # send over serial
        try:
            self.ser.write(encoded_data)
        except serial.SerialException as e:
            self.get_logger().error(f"Failed to write to serial port: {e}")
            self.ser.close()  # Close the serial port to trigger recovery

    def receive_serial_data(self):
        # read from serial
        if self.ser.in_waiting > 0:
            try:
                data = self.ser.read(self.ser.in_waiting)
            except serial.SerialException as e:
                self.get_logger().error(f"Failed to read from serial port: {e}")
                self.ser.close()  # Close the serial port to trigger recovery
                return
            # decode with COBS
            try:
                if len(data) > 1:
                    decoded_data = cobs.decode(data[:-1]) # throw out trailing zero
                else:
                    self.get_logger().error(f"Raw data too short: {data}")
                    return
            except cobs.DecodeError:
                self.get_logger().error("Failed to decode COBS data:")
                self.get_logger().error(f"{data}")
                return

            # check length
            if len(decoded_data) < 2:
                self.get_logger().error(f"Received data too short: {decoded_data}")
                return

            # unpack voltage
            raw_voltage, = struct.unpack('<H', decoded_data[0:2])
            voltage = raw_voltage * 3
            self.get_logger().info(f"Servo voltage: {voltage} mV")

            # TODO: broadcast voltage to a ROS2 topic
    
    def angle_to_pulse_width(self, angle: float) -> int:
        MIN_PULSE_WIDTH = 500 # us
        MAX_PULSE_WIDTH = 2500 # us
        # clamp angle to [0, 180]
        angle = max(0, min(180, angle))
        # map angle to pulse width
        pulse_width = MIN_PULSE_WIDTH + (angle / 180.0) * (MAX_PULSE_WIDTH - MIN_PULSE_WIDTH)
        return int(pulse_width)

    def calculate_crc16(self, data: bytearray) -> int:
        crc = 0xFFFF
        for byte in data:
            crc ^= byte
            for _ in range(8):
                if (crc & 0x0001):
                    crc >>= 1
                    crc ^= 0xA001
                else:
                    crc >>= 1
        return crc

def main():
    rclpy.init()
    node = JointAngleSender()
    rclpy.spin(node)
    rclpy.shutdown()    

if __name__ == '__main__':
    main()
