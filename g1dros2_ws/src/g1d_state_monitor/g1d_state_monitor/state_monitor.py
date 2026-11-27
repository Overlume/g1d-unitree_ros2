"""G1-D 只读状态监测节点。"""
import rclpy
import math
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

COMMON_JOINT_NAMES = {
    12: 'WAIST_YAW',
    15: 'L_SHOULDER_PITCH',
    16: 'L_SHOULDER_ROLL',
    17: 'L_SHOULDER_YAW',
    18: 'L_ELBOW',
    19: 'L_WRIST_ROLL',
    20: 'L_WRIST_PITCH',
    21: 'L_WRIST_YAW',
    22: 'R_SHOULDER_PITCH',
    23: 'R_SHOULDER_ROLL',
    24: 'R_SHOULDER_YAW',
    25: 'R_ELBOW',
    26: 'R_WRIST_ROLL',
    27: 'R_WRIST_PITCH',
    28: 'R_WRIST_YAW',
}


def joint_name(index, mode_pr):
    """根据用户提供的 G1-D 表解析索引，未知模式不猜测。"""
    if mode_pr not in (0, 1):
        return f'UNMAPPED_INDEX_{index}'

    if index == 14:
        return 'WAIST_PITCH' if mode_pr == 0 else 'WAIST_B'

    return COMMON_JOINT_NAMES.get(index, f'UNMAPPED_INDEX_{index}')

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

            self.get_logger().info(f'首帧 mode_pr={msg.mode_pr}')

            for index in sorted((*COMMON_JOINT_NAMES, 14)):
                if index >= len(msg.motor_state):
                    self.get_logger().warning(
                        f'消息数组中不存在索引 {index}'
                    )
                    continue

                motor = msg.motor_state[index]
                name = joint_name(index, msg.mode_pr)
                self.get_logger().info(
                    f'index={index} name={name} '
                    f'q={motor.q:.5f} dq={motor.dq:.5f} '
                    f'tau_est={motor.tau_est:.5f}'
                )

            imu = msg.imu_state
            quaternion = list(imu.quaternion)
            finite = all(math.isfinite(x) for x in quaternion)
            norm = math.sqrt(sum(x * x for x in quaternion))

            self.get_logger().info(
                f'首帧 IMU：quaternion={quaternion}，'
                f'范数={norm:.6f}，'
                f'gyroscope={list(imu.gyroscope)}，'
                f'accelerometer={list(imu.accelerometer)}，'
                f'rpy={list(imu.rpy)}'
            )

            if not finite or norm < 1e-6:
                self.get_logger().warning(
                    '首帧 IMU 四元数无效，不用于姿态计算。'
                )
            elif abs(norm - 1.0) > 0.01:
                self.get_logger().warning(
                    '首帧 IMU 四元数范数偏离 1，需进一步核实。'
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