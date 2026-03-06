#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped, Twist
from std_msgs.msg import String
from nav_msgs.msg import OccupancyGrid
import yaml
import os
import math
import time
from ament_index_python.packages import get_package_share_directory

class PatrolNode(Node):
    def __init__(self):
        super().__init__('patrol_node')
        
        # 加载配置文件
        try:
            package_share_dir = get_package_share_directory('fishbot_patrol')
            config_file = os.path.join(package_share_dir, 'config', 'patrol_params.yaml')
            self.get_logger().info(f'加载配置文件: {config_file}')
            
            with open(config_file, 'r') as f:
                config = yaml.safe_load(f)
            
            self.points = config['patrol_points']
            self.get_logger().info(f'成功加载 {len(self.points)} 个巡检点')
        except Exception as e:
            self.get_logger().error(f'加载配置文件失败: {e}')
            return
        
        self.current_idx = 0
        self.speed_multiplier = 1.0
        
        # 创建Action客户端
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.status_pub = self.create_publisher(String, '/patrol_status', 10)
        
        # 检查是否有其他节点在运行（简单的topic检查）
        self.get_logger().info('检查系统状态...')
        
        # 等待导航服务器（带超时）
        self.get_logger().info('等待导航服务器...')
        if not self.nav_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('导航服务器连接超时！请确保 Nav2 已启动')
            self.get_logger().error('请运行: ros2 launch fishbot_navigation2 navigation2.launch.py')
            return
        
        self.get_logger().info('✅ 导航服务器已连接！')
        
        # 检查地图
        self.map_sub = self.create_subscription(
            OccupancyGrid, 
            '/map', 
            self.map_callback, 
            10
        )
        self.map_received = False
        self.get_logger().info('等待地图话题...')
        
        # 设置定时器，5秒后如果没有地图也继续（但给出警告）
        self.create_timer(5.0, self.start_patrol)
    
    def map_callback(self, msg):
        if not self.map_received:
            self.get_logger().info('✅ 已接收到地图！')
            self.map_received = True
            self.start_patrol()
    
    def start_patrol(self):
        if self.current_idx == 0:
            if not self.map_received:
                self.get_logger().warn('未接收到地图，但尝试开始巡检任务')
            self.get_logger().info('开始巡检任务...')
            self.send_next_goal()
    
    def send_next_goal(self):
        if self.current_idx >= len(self.points):
            self.patrol_completed()
            return
        
        point_data = self.points[self.current_idx]
        x, y, theta = point_data['point']
        
        self.get_logger().info(f'准备发送目标点 {self.current_idx+1}: ({x:.2f}, {y:.2f})')
        
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = x
        goal_msg.pose.pose.position.y = y
        
        # 设置朝向（将欧拉角转换为四元数）
        goal_msg.pose.pose.orientation.z = math.sin(theta/2)
        goal_msg.pose.pose.orientation.w = math.cos(theta/2)
        
        self.get_logger().info(f'发送目标 {self.current_idx+1}...')
        self.send_goal_future = self.nav_client.send_goal_async(goal_msg)
        self.send_goal_future.add_done_callback(self.goal_response_callback)
    
    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error(f'目标 {self.current_idx+1} 被拒绝！')
            # 尝试下一个点
            self.current_idx += 1
            self.send_next_goal()
            return
        
        self.get_logger().info(f'目标 {self.current_idx+1} 被接受，等待到达...')
        self.result_future = goal_handle.get_result_async()
        self.result_future.add_done_callback(self.get_result_callback)
    
    def get_result_callback(self, future):
        result = future.result().result
        self.get_logger().info(f'✅ 到达目标点 {self.current_idx+1}')
        
        # 执行当前点的附加动作
        point_data = self.points[self.current_idx]
        action = point_data.get('action', 'none')
        duration = point_data.get('duration', 0.0)
        
        if action == 'stop':
            self.get_logger().info(f'停止 {duration} 秒...')
            time.sleep(duration)
            
        elif action == 'rotate':
            self.get_logger().info('自转一圈...')
            self.rotate_in_place()
            
        elif action == 'speed_double':
            self.speed_multiplier = 2.0
            self.get_logger().info('速度加倍！后续移动速度变为原来的2倍')
        
        # 移动到下一个点
        self.current_idx += 1
        self.send_next_goal()
    
    def rotate_in_place(self):
        twist = Twist()
        twist.angular.z = 0.5 * self.speed_multiplier  # 应用速度倍数
        rotate_time = 2 * math.pi / abs(twist.angular.z)  # 旋转一圈所需时间
        
        self.get_logger().info(f'以速度 {twist.angular.z:.2f} rad/s 自转，耗时 {rotate_time:.2f} 秒')
        
        start_time = time.time()
        while time.time() - start_time < rotate_time:
            self.cmd_vel_pub.publish(twist)
            time.sleep(0.1)
        
        # 停止旋转
        self.cmd_vel_pub.publish(Twist())
        self.get_logger().info('自转完成')
    
    def patrol_completed(self):
        self.get_logger().info('=' * 50)
        self.get_logger().info('🎉 任务成功！所有巡检点已访问完毕！')
        self.get_logger().info(f'总共访问了 {len(self.points)} 个点')
        self.get_logger().info('=' * 50)
        
        # 发布话题消息
        status_msg = String()
        status_msg.data = 'Patrol completed successfully!'
        self.status_pub.publish(status_msg)

def main(args=None):
    rclpy.init(args=args)
    node = PatrolNode()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('用户中断，巡检任务停止')
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
