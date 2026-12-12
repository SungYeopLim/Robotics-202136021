import rclpy
from rclpy.node import Node
from tf2_geometry_msgs import PointStamped
from sensor_msgs.msg import LaserScan
import tf2_ros
import math

class TFListener(Node):
    def __init__(self):
        super().__init__('tf_listener')

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # 타이머 대신 /scan을 구독해서, 스캔이 들어올 때마다 lookup_tf를 실행
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.lookup_tf, 10)

    def lookup_tf(self, msg: LaserScan):
        # 스캔 구조(점 개수, 시작 각도, 각도 간격) 출력
        self.get_logger().info(
            f"points: {len(msg.ranges)}, "
            f"angle_min: {math.degrees(msg.angle_min):.1f} deg, "
            f"angle_increment: {math.degrees(msg.angle_increment):.2f} deg")

        for i, distance in enumerate(msg.ranges):
            # inf, nan은 측정 범위 안에 물체가 없다는 뜻이므로 건너뜀
            if not math.isfinite(distance):
                continue

            # i번째 점의 각도 = 시작 각도 + i * 각도 간격
            theta = msg.angle_min + i * msg.angle_increment
            x = math.cos(theta) * distance
            y = math.sin(theta) * distance

            point = PointStamped()
            point.header.frame_id = 'hello_laser'
            point.header.stamp = rclpy.time.Time().to_msg()
            point.point.x = x
            point.point.y = y
            point.point.z = 0.0

            try:
                transformed = self.tf_buffer.transform(point, 'hello_base_link')

                self.get_logger().info(f"[{i}] TF point: x={transformed.point.x:.2f}, y={transformed.point.y:.2f}, z={transformed.point.z:.2f}")

            except Exception as e:
                self.get_logger().warn(f"TF not ready: {e}")
                return

def main():
    rclpy.init()
    node = TFListener()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
