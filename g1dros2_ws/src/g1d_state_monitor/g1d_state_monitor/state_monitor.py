"""G1-D 只读状态监测节点。"""
import rclpy
from time import monotonic
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy,
    HistoryPolicy,
)
from unitree_hg.msg import LowState


class G1DStateMonitor(Node):
    """只读接收 G1-D 状态消息。"""

    def __init__(self):
        super().__init__('g1d_state_monitor')
        self.received_count = 0
        self.previous_count = 0
        self.previous_report_time = monotonic()
        self.latest_tick = None
        self.started_at = monotonic()
        self.last_received_at = None
        self.timeout_seconds = 2.0
        self.is_timed_out = False
        self.report_timer = self.create_timer(1.0, self.report_statistics)

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.subscription = self.create_subscription(
            LowState,
            '/lowstate',
            self.on_lowstate,
            qos,
        )
        
        self.get_logger().info(f'已订阅 {self.subscription.topic_name}，等待状态消息。')

    def on_lowstate(self, msg):
        """计数，并仅打印首条消息摘要。"""
        self.last_received_at = monotonic()
        if self.is_timed_out:
            self.get_logger().info('状态消息接收已恢复。')
            self.is_timed_out = False

        self.received_count += 1
        self.latest_tick = msg.tick

        if self.received_count == 1:
            self.get_logger().info(
                f'收到首条 LowState：tick={msg.tick}，'
                f'电机数组容量={len(msg.motor_state)}'
            )

    def report_statistics(self):
        """根据本机单调时钟统计接收频率。"""
        now = monotonic()
        self.check_timeout(now)
        elapsed = now - self.previous_report_time
        received = self.received_count - self.previous_count
        frequency = received / elapsed if elapsed > 0 else 0.0

        self.get_logger().info(
            f'累计={self.received_count}，'
            f'本窗口接收={received}，'
            f'接收频率={frequency:.1f} Hz，'
            f'最新 tick={self.latest_tick}'
        )

        self.previous_count = self.received_count
        self.previous_report_time = now

    def check_timeout(self, now):
        """检查启动后无消息或接收中断，仅在进入超时时报警。"""
        reference = (
            self.last_received_at
            if self.last_received_at is not None
            else self.started_at
        )
        silence = now - reference

        if silence >= self.timeout_seconds and not self.is_timed_out:
            self.is_timed_out = True
            self.get_logger().warning(
                f'状态接收超时：已 {silence:.1f} 秒未收到消息。'
            )


def main(args=None):
    node = None
    try:
        rclpy.init(args=args)
        node = G1DStateMonitor()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()