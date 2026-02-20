#!/usr/bin/env python3
# apt install -y python3-smbus2 ros-<distro>-rclpy ros-<distro>-sensor-msgs ros-<distro>-std-msgs

import math
import time
from smbus2 import SMBus

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64

# ==========================
# ROS2 CONFIG
# ==========================
TOPIC_IMU = "/imu/data"
TOPIC_HEADING_DEG = "/imu/heading_deg"
FRAME_ID = "imu_link"
PUBLISH_EVERY_SEC = 0.01  # 100 Hz

# ==========================
# I2C ADDRESSES
# ==========================
BUS_ID = 1
ADDR_LSM303D = 0x1D
ADDR_GYRO = 0x6B

# ==========================
# PHYSICAL CONSTANTS
# ==========================
ACC_COUNTS_PER_G = 17000.0
G = 9.80665

GYRO_DPS_PER_LSB = 0.07
DEG2RAD = math.pi / 180.0
RAD2DEG = 180.0 / math.pi

# ==========================
# LSM303D REGISTERS
# ==========================
CTRL1 = 0x20
CTRL2 = 0x21
CTRL5 = 0x24
CTRL6 = 0x25
CTRL7 = 0x26

OUT_X_L_A = 0x28
OUT_X_L_M = 0x08

# ==========================
# GYRO REGISTERS
# ==========================
GYRO_CTRL1 = 0x20
GYRO_OUT_X_L = 0x28

# ==========================
# MAG CALIBRATION
# ==========================
M_MIN = (-32767, -32767, -32767)
M_MAX = (32767, 32767, 32767)
FROM_VECTOR = (1.0, 0.0, 0.0)

# ==========================
# FILTRES / SEUILS
# ==========================
ACC_DEADBAND_MPS2 = 0.05
GYRO_DEADBAND_RADS_X = 0.05
GYRO_DEADBAND_RADS_Y = 0.05
GYRO_DEADBAND_RADS_Z = 0.05

# ==========================
# UTILS
# ==========================
def to_int16(lo, hi):
    v = (hi << 8) | lo
    return v - 65536 if v > 32767 else v

def deadband(x: float, thr: float) -> float:
    return 0.0 if abs(x) < thr else x

class Vec3:
    def __init__(self, x, y, z):
        self.x, self.y, self.z = float(x), float(y), float(z)

    def dot(self, o):
        return self.x * o.x + self.y * o.y + self.z * o.z

    def norm(self):
        return math.sqrt(self.x * self.x + self.y * self.y + self.z * self.z)

    def normalize(self):
        n = self.norm()
        return self if n == 0 else Vec3(self.x / n, self.y / n, self.z / n)

def sub(a: Vec3, b: Vec3) -> Vec3:
    return Vec3(a.x - b.x, a.y - b.y, a.z - b.z)

def cross(a: Vec3, b: Vec3) -> Vec3:
    return Vec3(
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x
    )

def accel_counts_to_mps2(a_counts: Vec3) -> Vec3:
    scale = G / ACC_COUNTS_PER_G
    return Vec3(a_counts.x * scale, a_counts.y * scale, a_counts.z * scale)

def compute_roll_pitch_from_accel(a_mps2: Vec3):
    ax, ay, az = a_mps2.x, a_mps2.y, a_mps2.z
    roll = math.atan2(ay, az)
    pitch = math.atan2(-ax, math.sqrt(ay * ay + az * az))
    return roll, pitch

def gravity_vector_from_roll_pitch(roll: float, pitch: float) -> Vec3:
    gx = -G * math.sin(pitch)
    gy =  G * math.sin(roll) * math.cos(pitch)
    gz =  G * math.cos(roll) * math.cos(pitch)
    return Vec3(gx, gy, gz)

def gyro_deadband_per_axis(v: Vec3) -> Vec3:
    return Vec3(
        deadband(v.x, GYRO_DEADBAND_RADS_X) if GYRO_DEADBAND_RADS_X > 0 else v.x,
        deadband(v.y, GYRO_DEADBAND_RADS_Y) if GYRO_DEADBAND_RADS_Y > 0 else v.y,
        deadband(v.z, GYRO_DEADBAND_RADS_Z) if GYRO_DEADBAND_RADS_Z > 0 else v.z,
    )

def deadband_vec(v: Vec3, thr: float) -> Vec3:
    if thr <= 0.0:
        return v
    return Vec3(deadband(v.x, thr), deadband(v.y, thr), deadband(v.z, thr))

def euler_to_quat(roll: float, pitch: float, yaw: float):
    # quaternion (x, y, z, w)
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)

    w = cr * cp * cy + sr * sp * sy
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy
    return x, y, z, w

# ==========================
# IMU DRIVER
# ==========================
class IMUDriver:
    def __init__(self, bus):
        self.bus = bus
        self.cx = (M_MIN[0] + M_MAX[0]) / 2
        self.cy = (M_MIN[1] + M_MAX[1]) / 2
        self.cz = (M_MIN[2] + M_MAX[2]) / 2

    def init(self):
        self.bus.write_byte_data(ADDR_LSM303D, CTRL1, 0x57)
        self.bus.write_byte_data(ADDR_LSM303D, CTRL2, 0x00)
        self.bus.write_byte_data(ADDR_LSM303D, CTRL5, 0x64)
        self.bus.write_byte_data(ADDR_LSM303D, CTRL6, 0x20)
        self.bus.write_byte_data(ADDR_LSM303D, CTRL7, 0x00)
        self.bus.write_byte_data(ADDR_GYRO, GYRO_CTRL1, 0x0F)

    def read_accel_counts(self) -> Vec3:
        d = self.bus.read_i2c_block_data(ADDR_LSM303D, OUT_X_L_A | 0x80, 6)
        return Vec3(to_int16(d[0], d[1]), to_int16(d[2], d[3]), to_int16(d[4], d[5]))

    def read_mag(self) -> Vec3:
        d = self.bus.read_i2c_block_data(ADDR_LSM303D, OUT_X_L_M | 0x80, 6)
        return Vec3(to_int16(d[0], d[1]), to_int16(d[2], d[3]), to_int16(d[4], d[5]))

    def read_gyro_counts(self) -> Vec3:
        d = self.bus.read_i2c_block_data(ADDR_GYRO, GYRO_OUT_X_L | 0x80, 6)
        return Vec3(to_int16(d[0], d[1]), to_int16(d[2], d[3]), to_int16(d[4], d[5]))

    def heading_deg(self):
        a_counts = self.read_accel_counts()
        a = accel_counts_to_mps2(a_counts)

        m = self.read_mag()
        mc = Vec3(m.x - self.cx, m.y - self.cy, m.z - self.cz)

        a_n = a.normalize()
        E = cross(mc, a_n).normalize()
        N = cross(a_n, E).normalize()

        f = Vec3(*FROM_VECTOR)
        h = math.degrees(math.atan2(E.dot(f), N.dot(f)))
        if h < 0:
            h += 360
        return h

def calibrate_gyro_bias(imu: IMUDriver, seconds: float = 5.0, hz: float = 200.0) -> Vec3:
    n = max(1, int(seconds * hz))
    dt = 1.0 / hz
    sx = sy = sz = 0.0
    for _ in range(n):
        g = imu.read_gyro_counts()
        sx += g.x * GYRO_DPS_PER_LSB * DEG2RAD
        sy += g.y * GYRO_DPS_PER_LSB * DEG2RAD
        sz += g.z * GYRO_DPS_PER_LSB * DEG2RAD
        time.sleep(dt)
    return Vec3(sx / n, sy / n, sz / n)

def calibrate_accel_offset_mps2(imu: IMUDriver, seconds: float = 5.0, hz: float = 200.0) -> Vec3:
    n = max(1, int(seconds * hz))
    dt = 1.0 / hz
    sax = say = saz = 0.0
    for _ in range(n):
        a_counts = imu.read_accel_counts()
        a = accel_counts_to_mps2(a_counts)
        sax += a.x; say += a.y; saz += a.z
        time.sleep(dt)

    a_mean = Vec3(sax / n, say / n, saz / n)
    roll0, pitch0 = compute_roll_pitch_from_accel(a_mean)
    g0 = gravity_vector_from_roll_pitch(roll0, pitch0)
    return Vec3(a_mean.x - g0.x, a_mean.y - g0.y, a_mean.z - g0.z)

class ImuPublisher(Node):
    def __init__(self):
        super().__init__("imu_publisher")
        self.pub_imu = self.create_publisher(Imu, TOPIC_IMU, 10)
        self.pub_heading = self.create_publisher(Float64, TOPIC_HEADING_DEG, 10)

        self.bus = SMBus(BUS_ID)
        self.imu = IMUDriver(self.bus)
        self.imu.init()

        self.get_logger().info("Calibration gyro: ne pas bouger pendant 5 s...")
        self.gyro_bias = calibrate_gyro_bias(self.imu, 5.0, 200.0)
        self.get_logger().info(f"GYRO_BIAS_RADS = ({self.gyro_bias.x:.6f}, {self.gyro_bias.y:.6f}, {self.gyro_bias.z:.6f})")

        self.get_logger().info("Calibration accel: ne pas bouger pendant 5 s...")
        self.accel_offset = calibrate_accel_offset_mps2(self.imu, 5.0, 200.0)
        self.get_logger().info(f"ACC_OFFSET_MPS2 = ({self.accel_offset.x:.6f}, {self.accel_offset.y:.6f}, {self.accel_offset.z:.6f})")

        self.timer = self.create_timer(PUBLISH_EVERY_SEC, self.tick)
        self.get_logger().info(f"Publishing Imu on {TOPIC_IMU} and heading on {TOPIC_HEADING_DEG}")

    def tick(self):
        stamp = self.get_clock().now().to_msg()

        heading_deg = self.imu.heading_deg()
        yaw = heading_deg * DEG2RAD

        a_raw_mps2 = accel_counts_to_mps2(self.imu.read_accel_counts())
        a_corr = sub(a_raw_mps2, self.accel_offset)
        a_corr_f = deadband_vec(a_corr, ACC_DEADBAND_MPS2)

        roll, pitch = compute_roll_pitch_from_accel(a_corr_f)
        g_vec = gravity_vector_from_roll_pitch(roll, pitch)

        # Accélération linéaire (sans gravité)
        a_lin = Vec3(a_corr.x - g_vec.x, a_corr.y - g_vec.y, a_corr.z - g_vec.z)
        a_lin_f = deadband_vec(a_lin, ACC_DEADBAND_MPS2)

        # Gyro rad/s
        g_counts = self.imu.read_gyro_counts()
        g_rads_raw = Vec3(
            g_counts.x * GYRO_DPS_PER_LSB * DEG2RAD,
            g_counts.y * GYRO_DPS_PER_LSB * DEG2RAD,
            g_counts.z * GYRO_DPS_PER_LSB * DEG2RAD,
        )
        g_rads = sub(g_rads_raw, self.gyro_bias)
        g_rads = gyro_deadband_per_axis(g_rads)

        qx, qy, qz, qw = euler_to_quat(roll, pitch, yaw)

        imu_msg = Imu()
        imu_msg.header.stamp = stamp
        imu_msg.header.frame_id = FRAME_ID

        imu_msg.orientation.x = qx
        imu_msg.orientation.y = qy
        imu_msg.orientation.z = qz
        imu_msg.orientation.w = qw

        imu_msg.angular_velocity.x = g_rads.x
        imu_msg.angular_velocity.y = g_rads.y
        imu_msg.angular_velocity.z = g_rads.z

        imu_msg.linear_acceleration.x = a_lin_f.x
        imu_msg.linear_acceleration.y = a_lin_f.y
        imu_msg.linear_acceleration.z = a_lin_f.z

        # covariances non estimées
        imu_msg.orientation_covariance[0] = -1.0
        imu_msg.angular_velocity_covariance[0] = -1.0
        imu_msg.linear_acceleration_covariance[0] = -1.0

        self.pub_imu.publish(imu_msg)

        h = Float64()
        h.data = heading_deg
        self.pub_heading.publish(h)

    def destroy_node(self):
        try:
            self.bus.close()
        except Exception:
            pass
        super().destroy_node()

def main():
    rclpy.init()
    node = ImuPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
