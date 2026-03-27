从# 麦糟机器人任务状态机初步实现

import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Empty
from std_srvs.srv import Trigger

class MaltTaskStateMachine(Node):
    def __init__(self):
        super().__init__('malt_task_state_machine')

        # 状态机状态
        self.state = "IDLE"

        # 订阅和发布
        self.task_state_pub = self.create_publisher(String, '/malt_task_state', 10)
        self.task_start_sub = self.create_subscription(String, '/malt_task_start', self.start_task_callback, 10)
        self.task_abort_sub = self.create_subscription(Empty, '/malt_task_abort', self.abort_task_callback, 10)

        # 服务客户端
        self.open_hatch_client = self.create_client(Trigger, '/open_hatch')
        self.close_hatch_client = self.create_client(Trigger, '/close_hatch')
        self.start_discharge_client = self.create_client(Trigger, '/start_discharge')
        self.stop_discharge_client = self.create_client(Trigger, '/stop_discharge')

        self.get_logger().info("Malt Task State Machine Node Initialized")

    def start_task_callback(self, msg):
        self.get_logger().info(f"Task started with command: {msg.data}")
        self.state = "STARTED"
        self.task_state_pub.publish(String(data=self.state))
        # TODO: 实现状态机逻辑

    def abort_task_callback(self, msg):
        self.get_logger().warn("Task aborted!")
        self.state = "ABORTED"
        self.task_state_pub.publish(String(data=self.state))
        # TODO: 实现任务中止逻辑

    def call_service(self, client, request):
        while not client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info(f"Waiting for {client.srv_name} service...")
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future)
        return future.result()

def main(args=None):
    rclpy.init(args=args)
    node = MaltTaskStateMachine()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Shutting down Malt Task State Machine Node")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()