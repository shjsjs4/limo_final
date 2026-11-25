"""라이다 스캔의 점 개수를 항상 같게 맞춰 다시 내보내는 노드.

LIMO의 YDLidar는 한 바퀴마다 점 개수가 248~250개로 조금씩 달라집니다.
slam_toolbox는 첫 스캔의 개수와 다른 스캔을 모두 버리기 때문에 지도가 그려지지 않습니다.
이 노드는 첫 스캔의 각도 범위와 간격을 기준으로 매 스캔을 같은 개수로 다시 맞춥니다.

사용: ros2 run my_limo_planner scan_fixer
      그리고 SLAM 명령에서 scan_topic:=/scan_fixed 로 바꿉니다.
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class ScanFixer(Node):
    def __init__(self):
        super().__init__('scan_fixer')
        self.declare_parameter('input_topic', '/scan')
        self.declare_parameter('output_topic', '/scan_fixed')
        input_topic = self.get_parameter('input_topic').value
        output_topic = self.get_parameter('output_topic').value

        # 기준 각도 범위와 점 개수 (첫 스캔으로 정함)
        self.angle_min = None
        self.angle_increment = None
        self.count = None

        # 센서 QoS로 받으면 Best Effort와 Reliable 발행자 모두에서 받을 수 있습니다.
        self.sub = self.create_subscription(
            LaserScan, input_topic, self.scan_callback, qos_profile_sensor_data)
        self.pub = self.create_publisher(LaserScan, output_topic, qos_profile_sensor_data)
        self.get_logger().info(f'{input_topic} -> {output_topic} 스캔 개수 보정 시작')

    def scan_callback(self, msg):
        if msg.angle_increment == 0.0 or not msg.ranges:
            return

        if self.count is None:
            span = msg.angle_max - msg.angle_min
            self.count = int(round(span / msg.angle_increment)) + 1
            self.angle_min = msg.angle_min
            self.angle_increment = span / (self.count - 1)
            self.get_logger().info(
                f'기준: {self.count}개, {math.degrees(msg.angle_min):.1f}~'
                f'{math.degrees(msg.angle_max):.1f}도, '
                f'간격 {math.degrees(self.angle_increment):.3f}도')

        has_intensity = len(msg.intensities) == len(msg.ranges)
        ranges = [math.inf] * self.count
        intensities = [0.0] * self.count if has_intensity else []

        # 출력의 각 각도에 가장 가까운 입력 점을 가져옵니다. 범위 밖은 inf(측정 없음)로 둡니다.
        for j in range(self.count):
            angle = self.angle_min + j * self.angle_increment
            i = int(round((angle - msg.angle_min) / msg.angle_increment))
            if 0 <= i < len(msg.ranges):
                ranges[j] = msg.ranges[i]
                if has_intensity:
                    intensities[j] = msg.intensities[i]

        out = LaserScan()
        out.header = msg.header
        out.angle_min = self.angle_min
        out.angle_increment = self.angle_increment
        out.angle_max = self.angle_min + (self.count - 1) * self.angle_increment
        out.time_increment = msg.time_increment
        out.scan_time = msg.scan_time
        out.range_min = msg.range_min
        out.range_max = msg.range_max
        out.ranges = ranges
        out.intensities = intensities
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = ScanFixer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
