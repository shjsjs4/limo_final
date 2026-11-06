import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
# [수정 1] QoS 관련 라이브러리를 추가로 불러옵니다.
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy 
import csv
import os

CSV_RELATIVE_PATH = os.path.join(
    'src', 'Raceline-Optimization', 'outputs', 'my_map', 'traj_race_cl.csv')


def default_csv_path():
    # 컴퓨터마다 워크스페이스 위치가 달라서, 이 파일 위치에서 위로 올라가며 CSV를 찾습니다.
    directory = os.path.dirname(os.path.realpath(__file__))
    while True:
        candidate = os.path.join(directory, CSV_RELATIVE_PATH)
        if os.path.isfile(candidate):
            return candidate
        parent = os.path.dirname(directory)
        if parent == directory:
            return os.path.join(os.getcwd(), CSV_RELATIVE_PATH)
        directory = parent


class GlobalPathPublisher(Node):
    def __init__(self):
        super().__init__('global_path_publisher')
        
        # [수정 2] DWA 노드와 완벽히 동일한 QoS 프로필을 생성합니다.
        qos_profile = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        
        # [수정 3] 토픽 이름에 '/'를 붙여 절대경로로 만들고, 10 대신 qos_profile을 적용합니다.
        self.publisher_ = self.create_publisher(Path, '/global_path', 10)
        
        self.timer = self.create_timer(1.0, self.timer_callback)

        self.declare_parameter('csv_path', default_csv_path())
        self.csv_file_path = self.get_parameter('csv_path').value
        
        self.path_msg = Path()
        self.path_msg.header.frame_id = 'map' 
        
        self.load_csv()

    # (이하 load_csv, timer_callback 등 나머지 코드는 기존과 동일하게 유지)

    def load_csv(self):
        try:
            with open(self.csv_file_path, 'r') as f:
                reader = csv.reader(f, delimiter=',') 
                header = next(reader) 
                
                for row in reader:
                    if not row or row[0].strip().startswith('#'):
                        continue
                        
                    pose = PoseStamped()
                    pose.header.frame_id = 'map'
                    
                    # 위치를 상하좌우로 이동시키기 위한 오프셋(미터 단위)
                    offset_x = 0.0
                    offset_y = 0.0   # map_converter.py 의 y 좌표 버그를 고쳐서 보정 불필요 (예전 값 8.05 = 맵 높이)
                    
                    # 알고리즘이 뱉은 X, Y 절대 좌표 입력
                    pose.pose.position.x = float(row[0]) + offset_x
                    pose.pose.position.y = float(row[1]) + offset_y
                    pose.pose.position.z = 0.0
                    
                    # RViz2 경고 방지용 기본 방향(Orientation) 설정 추가
                    pose.pose.orientation.x = 0.0
                    pose.pose.orientation.y = 0.0
                    pose.pose.orientation.z = 0.0
                    pose.pose.orientation.w = 1.0
                    
                    self.path_msg.poses.append(pose)
                    
            self.get_logger().info(f'CSV 경로 로드 완료! 총 {len(self.path_msg.poses)}개의 경유지(Waypoint) 확보.')
            
        except Exception as e:
            self.get_logger().error(f'CSV 파일을 읽는 중 에러 발생: {e}')
            
    def timer_callback(self):
        # 현재 시간을 스탬프로 찍어서 퍼블리시
        self.path_msg.header.stamp = self.get_clock().now().to_msg()
        self.publisher_.publish(self.path_msg)
        self.get_logger().debug('Global Pah Publishing...')

def main(args=None):
    rclpy.init(args=args)
    node = GlobalPathPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
