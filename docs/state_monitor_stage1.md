# 只读状态监测节点阶段记录

日期：2026-11-27

## 现场环境
- 项目目录：/home/lzk/project/lmj
- 工作空间：g1dros2_ws
- Conda 环境：lmj，Python 3.10.22
- ROS 2 Humble，RMW 为 rmw_cyclonedds_cpp
- 网卡：enxc817f52db64e，192.168.123.222/24

## 真机验证
- /lowstate 发布端声明类型为 unitree_hg/msg/LowState。
- 发布端 QoS：RELIABLE、VOLATILE、KEEP_LAST(1)。
- ROS CLI 和自有 rclpy 节点均实际接收并解析了消息。
- 接收频率约 1042 Hz，不能直接视为内部控制频率。
- motor_state 数组容量为 35。
- 单帧中索引 12、13、15～28 有非零电压及温度。
- 该帧 IMU 字段全零，姿态数据不可直接使用。

## 独立模拟验证
- 测试话题：/g1d_test/no_state。
- 模拟 tick=123，发布频率 10 Hz。
- 验证了无消息超时、恢复接收、发布停止后再次超时。
- 测试数据不属于真机采样。

## 已实现
- 只读订阅、首帧摘要、累计计数、窗口接收频率。
- 使用单调时钟检查 2 秒消息超时。
- 超时进入时报警一次，恢复时提示。
- 正常退出及显示重映射后的话题。

## 待核实
- 有效电机数和关节索引映射。
- tick 的单位与含义。
- IMU 全零的原因。
- 尚未验证 CSV、rosbag2、丢包率及长期运行。
