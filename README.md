# GNSS_INS_fusionNav

## 1. 项目简介
本项目是一个基于 C++11 开发的 Error-State Kalman Filter (ESKF) 紧组合导航仿真引擎。
主要用于验证在恶劣观测条件下（如高斯白噪声、钟差漂移、传感器时间戳错位）的滤波器收敛性与鲁棒性。

## 2. 核心特性 (Features)
- **纯手工 C++ 多线程架构**：未使用 ROS 等庞大中间件，基于 `std::thread` 和 `std::condition_variable` 实现底层数据流的异步解耦。
- **全真 3D 物理运动学模型**：支持在 ENU 坐标系下的真值推演，非简单的一维标量模拟。
- **恶劣工况物理注入**：
  - 动态时间戳错位 (Jitter Simulation)：利用随机数模拟 GNSS 串口传输产生的 0~50ms 随机延迟。
  - 隐式零偏与时钟漂移注入。
- **对齐与插值机制**：实现了基于时间戳的 IMU 队列截断与状态回溯逻辑。

## 3. 依赖项 (Dependencies)
- **C++ Standard**: C++14 或以上
- **CMake**: >= 3.10
- **Eigen3**: 用于底层矩阵运算

## 4. 编译与运行指南 (Build & Run)
```bash
mkdir build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release
make -j4
./my_fusion_node
```

```
[IMU 硬件中断 (高频 200Hz)]             [GNSS 硬件中断 (低频 1Hz)]
             |                                       |
             v                                       v
      imuCallback()                           gnssCallback()
  +--------------------+                  +--------------------+
  | 1. 加锁 imu_mutex_ |                  | 1. 加锁 gnss_mutex_  |
  | 2. 压入最新 IMU 帧 |                  | 2. 压入最新 GNSS 帧  |
  | 3. 剔除 5 秒前旧帧 |                  |                    |
  +--------------------+                  +--------------------+
             |                                       |
     [ imu_buffer_ ]                         [ gnss_buffer_ ]
     (滑动窗口数据池)                           (低频触发池)
             |                                       |
             |                                       | 3. 发送唤醒信号 
             |                                       v (notify_one)
             |                      ======================================
             |                     ||       [ 后台融合解算主线程 ]       ||
             |                     ||        fusionThreadLoop()          ||
             |                     ||                                    ||
             |                     ||  挂起等待: fusion_cv.wait_for()    ||
             |                      ======================================
             |                                       |
             +--------------------+------------------+
                                  |
                      [ 分支判断：被谁唤醒的？ ]
                        /                    \
            (被 GNSS 信号瞬间唤醒)      (100ms 没收到信号，超时唤醒)
                    /                            \
           【有量测：紧组合更新】             【无量测：纯惯性推演 (DR)】
         1. 循环读取 imu_buffer_            1. 循环读取 imu_buffer_
         2. predictIMU() 积分到 GNSS时刻      2. predictIMU() 消耗所有高频积压
         3. updateGNSS() 观测闭环            
                  \                              /
                   \                            /
                    +---> 输出当前最新高精度位姿 ---+
