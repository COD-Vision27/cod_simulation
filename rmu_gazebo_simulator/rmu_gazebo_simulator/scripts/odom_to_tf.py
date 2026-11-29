#!/usr/bin/env python3
import math

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.time import Time
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from tf2_ros import Buffer, TransformBroadcaster, TransformListener


def quat_inverse(q):
    """四元数 (x, y, z, w) 的逆。"""
    x, y, z, w = q
    return (-x, -y, -z, w)


def quat_multiply(a, b):
    """四元数乘法 a * b。"""
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def rotate_vector(q, v):
    """用四元数 (x, y, z, w) 旋转向量 v。"""
    x, y, z, w = q
    vx, vy, vz = v
    # t = 2 * (q_xyz × v)
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    # v' = v + w * t + q_xyz × t
    return (
        vx + w * tx + y * tz - z * ty,
        vy + w * ty + z * tx - x * tz,
        vz + w * tz + x * ty - y * tx,
    )


class OdomToTF(Node):
    def __init__(self):
        super().__init__("odom_to_tf")
        # 发布成 URDF 的根坐标系，避免和 robot_state_publisher 的树冲突
        self.declare_parameter("child_frame_id", "baselink")
        # True：把第一帧 /Odometry 的位姿（位置 + 朝向）作为 odom 坐标系原点，
        # 即 odom->baselink 启动时为单位变换，odom 原点与机器人初始位姿重合。
        # False：直接转发 /Odometry 的原始位姿。
        self.declare_parameter("zero_on_start", True)
        self.declare_parameter("odom_topic", "/Odometry")

        # 启动对齐：导航栈的 GICP 在收敛前会把 map->odom 填成它自己的 init_pose，
        # 这个初值带 15° 安装俯仰角，local costmap 会按它把静态地图烤进 odom 系，
        # 于是 RViz 里整个场地都是歪的，要等 LIO 出第一帧、GICP 自己收敛才恢复。
        # 这里在导航栈一启动时就用出生位姿发一次 /initialpose，让 map->odom 立即
        # 等于机器人出生位姿（位置 + 水平朝向），不再等 GICP 收敛。
        self.declare_parameter("publish_initial_pose", False)
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("spawn_x", 0.0)
        self.declare_parameter("spawn_y", 0.0)
        self.declare_parameter("spawn_z", 0.0)
        self.declare_parameter("spawn_yaw", 0.0)
        self.declare_parameter("initial_pose_topic", "/initialpose")
        # GICP 只有在已经收到过一帧点云（current_scan_frame_id_ 非空）时才接受
        # /initialpose。LIO 初始化要几十秒，这段时间先发一帧空点云让它记录
        # “odom” 这个 scan frame；空点云不参与配准，不会污染 GICP 的累加点云。
        self.declare_parameter("scan_topic", "/cloud_registered")

        self.child_frame_id = (
            self.get_parameter("child_frame_id").get_parameter_value().string_value
        )
        self.zero_on_start = (
            self.get_parameter("zero_on_start").get_parameter_value().bool_value
        )
        odom_topic = self.get_parameter("odom_topic").get_parameter_value().string_value

        self._publish_initial_pose = (
            self.get_parameter("publish_initial_pose").get_parameter_value().bool_value
        )
        self.map_frame = (
            self.get_parameter("map_frame").get_parameter_value().string_value
        )
        self.odom_frame = (
            self.get_parameter("odom_frame").get_parameter_value().string_value
        )
        self.scan_topic = (
            self.get_parameter("scan_topic").get_parameter_value().string_value
        )
        self._spawn = (
            self.get_parameter("spawn_x").get_parameter_value().double_value,
            self.get_parameter("spawn_y").get_parameter_value().double_value,
            self.get_parameter("spawn_z").get_parameter_value().double_value,
            self.get_parameter("spawn_yaw").get_parameter_value().double_value,
        )

        self.br = TransformBroadcaster(self)
        self.sub = self.create_subscription(Odometry, odom_topic, self.cb, 10)
        # 出生位姿 (x, y, z, qx, qy, qz, qw)，首帧到达时写入
        self._origin = None
        self._got_odom = False

        self._tf_buffer = Buffer(node=self)
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._wall_clock = Clock(clock_type=ClockType.SYSTEM_TIME)

        self._align_done = not self._publish_initial_pose
        self._align_start = None
        self._align_timeout = 120.0  # s，墙钟时间

        if self._publish_initial_pose:
            # 真实 /Odometry（LIO）出来之前，导航栈已经需要 odom->baselink。
            # 机器人此时静止在出生点，先按单位变换发布，等 /Odometry 到了就停。
            self._bootstrap_timer = self.create_timer(0.01, self._bootstrap_tf)

            topic = (
                self.get_parameter("initial_pose_topic")
                .get_parameter_value()
                .string_value
            )
            self._initial_pose_pub = self.create_publisher(
                PoseWithCovarianceStamped, topic, 10
            )
            self._scan_pub = self.create_publisher(PointCloud2, self.scan_topic, 10)
            self._align_timer = self.create_timer(
                0.05, self._align_timer_cb, clock=self._wall_clock
            )

    def _bootstrap_tf(self):
        """真实里程计出现前，先按单位变换发布 odom->baselink。"""
        if self._got_odom:
            return
        now = self.get_clock().now()
        if now.nanoseconds == 0:
            return  # /clock 还没开始
        t = TransformStamped()
        t.header.stamp = now.to_msg()
        t.header.frame_id = self.odom_frame
        t.child_frame_id = self.child_frame_id
        t.transform.rotation.w = 1.0
        self.br.sendTransform(t)

    @staticmethod
    def _rpy_from_quat(q):
        """四元数 (x, y, z, w) -> (roll, pitch, yaw)。"""
        x, y, z, w = q
        roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
        sinp = 2.0 * (w * y - z * x)
        pitch = math.asin(max(-1.0, min(1.0, sinp)))
        yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
        return roll, pitch, yaw

    def _pose_matches_spawn(self, transform):
        """map->baselink 是否已经和出生位姿重合（位置 + 水平朝向，且无俯仰/横滚）。"""
        sx, sy, _, syaw = self._spawn
        p = transform.translation
        q = transform.rotation
        roll, pitch, yaw = self._rpy_from_quat((q.x, q.y, q.z, q.w))
        dyaw = math.atan2(math.sin(yaw - syaw), math.cos(yaw - syaw))
        return (
            math.hypot(p.x - sx, p.y - sy) < 0.05
            and abs(dyaw) < 0.05
            and abs(roll) < 0.05
            and abs(pitch) < 0.05
        )

    def _publish_spawn_pose(self, stamp):
        sx, sy, sz, syaw = self._spawn
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = self.map_frame
        msg.pose.pose.position.x = sx
        msg.pose.pose.position.y = sy
        msg.pose.pose.position.z = sz
        msg.pose.pose.orientation.z = math.sin(syaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(syaw / 2.0)
        msg.pose.covariance[0] = 0.25
        msg.pose.covariance[7] = 0.25
        msg.pose.covariance[35] = 0.0685
        self._initial_pose_pub.publish(msg)

    def _publish_empty_scan(self, stamp):
        """发一帧空点云，只为了让 GICP 记录 current_scan_frame_id_。"""
        msg = PointCloud2()
        msg.header.stamp = stamp
        msg.header.frame_id = self.odom_frame
        msg.height = 1
        msg.width = 0
        msg.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        msg.is_bigendian = False
        msg.point_step = 12
        msg.row_step = 0
        msg.is_dense = True
        self._scan_pub.publish(msg)

    def _align_timer_cb(self):
        if self._align_done:
            return

        try:
            tf = self._tf_buffer.lookup_transform(
                self.map_frame, self.child_frame_id, Time()
            )
        except Exception:
            return  # 导航栈/GICP 还没起来

        now = self._wall_clock.now()
        if self._align_start is None:
            self._align_start = now
        elif (now - self._align_start).nanoseconds * 1e-9 > self._align_timeout:
            self.get_logger().warning(
                "initial pose alignment timeout, stop publishing /initialpose"
            )
            self._align_done = True
            return

        # 真实里程计已经出来，机器人可能不在出生点了，不再覆盖
        if self._got_odom:
            self._align_done = True
            return

        if self._pose_matches_spawn(tf.transform):
            self.get_logger().info(
                "map->%s already matches spawn pose, skip /initialpose"
                % self.child_frame_id
            )
            self._align_done = True
            return

        stamp = self.get_clock().now().to_msg()
        self._publish_empty_scan(stamp)
        self._publish_spawn_pose(stamp)
        self.get_logger().info(
            "publishing /initialpose at spawn (%.3f, %.3f, yaw=%.3f)"
            % (self._spawn[0], self._spawn[1], self._spawn[3]),
            throttle_duration_sec=1.0,
        )

    def cb(self, msg):
        self._got_odom = True

        t = TransformStamped()
        t.header.stamp = msg.header.stamp
        # 去掉命名空间前缀
        frame_id = msg.header.frame_id
        child_frame_id = msg.child_frame_id if msg.child_frame_id else "base_link"
        if "/" in frame_id:
            frame_id = frame_id.split("/")[-1]
        if "/" in child_frame_id:
            child_frame_id = child_frame_id.split("/")[-1]
        if self.child_frame_id:
            child_frame_id = self.child_frame_id
        t.header.frame_id = frame_id
        t.child_frame_id = child_frame_id

        p = msg.pose.pose.position
        q = msg.pose.pose.orientation

        if self.zero_on_start:
            if self._origin is None:
                self._origin = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
            ox, oy, oz, oqx, oqy, oqz, oqw = self._origin
            # T_rel = T_origin^-1 * T_now：把出生位姿（位置和朝向）扣掉，
            # 使 odom->baselink 首帧为单位变换。
            q_inv = quat_inverse((oqx, oqy, oqz, oqw))
            tx, ty, tz = rotate_vector(q_inv, (p.x - ox, p.y - oy, p.z - oz))
            rx, ry, rz, rw = quat_multiply(q_inv, (q.x, q.y, q.z, q.w))
        else:
            tx, ty, tz = p.x, p.y, p.z
            rx, ry, rz, rw = q.x, q.y, q.z, q.w

        t.transform.translation.x = tx
        t.transform.translation.y = ty
        t.transform.translation.z = tz
        t.transform.rotation.x = rx
        t.transform.rotation.y = ry
        t.transform.rotation.z = rz
        t.transform.rotation.w = rw
        self.br.sendTransform(t)


def main():
    rclpy.init()
    rclpy.spin(OdomToTF())


if __name__ == "__main__":
    main()
