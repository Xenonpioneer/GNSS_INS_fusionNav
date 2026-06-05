#include "eskf_fusion.h"
#include <iostream>
#include <thread>
#include <chrono>
#include <random>
#include <iomanip>

int main(){
    // 1. 系统状态初始化 (Filter Initialization)
    NavState init_state;
    init_state.pos.setZero();
    init_state.vel.setZero();
    init_state.C_bn = Eigen::Matrix3d::Identity();
    init_state.bg.setZero();
    init_state.ba.setZero();
    init_state.clock_bias_m = 0.0;

    Eigen::Matrix<double, 16, 1> P_diag_flat;
    // 位置、速度、姿态（欧拉角）、比力偏、角加速度偏、时钟偏(m)
    P_diag_flat << 10.0, 10.0, 10.0, 
                    1.0, 1.0, 1.0,
                    0.1, 0.1, 0.1, 
                    0.01, 0.01, 0.01, 
                    0.1, 0.1, 0.1, 
                    1000.0;
    Eigen::Matrix<double, 16, 1> Q_diag_flat;
    Q_diag_flat << 1e-4, 1e-4, 1e-4,    
                    1e-3, 1e-3, 1e-3,    
                    1e-5, 1e-5, 1e-5,    
                    1e-8, 1e-8, 1e-8,    
                    1e-6, 1e-6, 1e-6,    
                    100.0;

    ESKF_FusionEngine engine(init_state, P_diag_flat, Q_diag_flat);
    std::thread fusion_thread(&ESKF_FusionEngine::fusionThreadLoop, &engine);

    // 2. 环境噪声生成器配置
    std::random_device rd;
    std::mt19937 gen(rd());

    std::normal_distribution<double> jitter_dt(0.0, 0.0005); // 时钟抖动
    std::normal_distribution<double> noise_acc(0.0, 0.05); // 加速度噪声
    std::normal_distribution<double> noise_gyro(0.0, 0.002); // 角加速度噪声
    std::normal_distribution<double> noise_gnss(0.0, 2.0); // 伪距测量噪声

    // 恒定零偏，待ESKF估计
    Eigen::Vector3d true_ba(0.1, -0.05, 0.02); 
    Eigen::Vector3d true_bg(0.001, -0.002, 0.001);
    // 钟差漂移率 （等效漂移率）
    double true_clk_drift_rate = 5.0;
    // GNSS 与 INS 的时间随机错位
    std::uniform_real_distribution<double> gnss_offset_dist(0.0, 0.050);

    // 3. 运动学仿真主循环
    Eigen::Vector3d initial_pos(0.0, 0.0, 0.0); // 初始位置
    Eigen::Vector3d initial_vel(0.0, 0.0, 0.0); // 初始速度
    Eigen::Vector3d true_acc_n(1.0, 0.0, 0.0); // 初始加速度
    Eigen::Vector3d gravity_n(0.0, 0.0, -9.80665); // 重力矢量

    double current_imu_time = 0.0;

    std::cout << "\n[INFO] [SIL_Simulation] 运动学模型重构完成：三维向量学方程接管\n";
    std::cout << std::fixed << std::setprecision(3); // 统一保留3位小数
    
    std::cout << "[INFO] [SIL_Simulation] 初始位置 | Pos(E,N,U): [" 
              << std::setw(6) << initial_pos.x() << ", " 
              << std::setw(6) << initial_pos.y() << ", " 
              << std::setw(6) << initial_pos.z() << "] m\n";
              
    std::cout << "[INFO] [SIL_Simulation] 初始速度 | Vel(E,N,U): [" 
              << std::setw(6) << initial_vel.x() << ", " 
              << std::setw(6) << initial_vel.y() << ", " 
              << std::setw(6) << initial_vel.z() << "] m/s\n";
              
    std::cout << "[INFO] [SIL_Simulation] 指令机动 | Acc(E,N,U): [" 
              << std::setw(6) << true_acc_n.x() << ", " 
              << std::setw(6) << true_acc_n.y() << ", " 
              << std::setw(6) << true_acc_n.z() << "] m/s^2\n";
              
    std::cout << "[INFO] [SIL_Simulation] 仿真数据流已建立，开始高频推演...\n\n";

    for(int step = 1; step <= 2000; step++){
        // 3.1 物理时间推演
        double dt = 0.005 + jitter_dt(gen);
        if(dt < 0.001) dt = 0.001;
        current_imu_time += dt;

        // 3.2 计算系统绝对真值
        Eigen::Vector3d true_pos = initial_pos + initial_vel * current_imu_time
                                    + 0.5 * true_acc_n * current_imu_time * current_imu_time;
        Eigen::Vector3d true_vel = initial_vel + true_acc_n * current_imu_time;
        double true_clk_bias_m = 100.0 + true_clk_drift_rate * current_imu_time;

        // 3.3 构建 IMU 比力与角速度量测 200 Hz
        IMUFrame imu_data;
        imu_data.timestamp_ns = static_cast<uint64_t>(current_imu_time * 1e9);

        Eigen::Vector3d true_specific_force = true_acc_n - gravity_n;

        // 测量噪声
        Eigen::Vector3d noise_a(noise_acc(gen), noise_acc(gen), noise_acc(gen));
        Eigen::Vector3d noise_g(noise_gyro(gen), noise_gyro(gen), noise_gyro(gen));

        imu_data.acc = true_specific_force + true_ba + noise_a;
        imu_data.gyro = Eigen::Vector3d::Zero() + true_bg + noise_g;

        engine.imuCallback(imu_data);

        // 3.4 触发 GNSS 低频量测更新 1 Hz
        if (step % 200 == 0){
            std::this_thread::sleep_for(std::chrono::milliseconds(50));

            double random_offset = gnss_offset_dist(gen);
            double gnss_time = current_imu_time - random_offset;

            Eigen::Vector3d gnss_true_pos = initial_pos + initial_vel * gnss_time
                                            + 0.5 * true_acc_n * gnss_time * gnss_time;
            double gnss_clk_bias_m = 100.0 + true_clk_drift_rate * gnss_time;

            GNSSFrame gnss_data;
            gnss_data.timestamp_ns = static_cast<uint64_t>(gnss_time * 1e9);
            
            // 四面体空间星座构型 (GDOP)
            gnss_data.sat_pos.push_back(Eigen::Vector3d(0, 0, 20000000));
            gnss_data.sat_pos.push_back(Eigen::Vector3d(10000000, 0, 15000000));
            gnss_data.sat_pos.push_back(Eigen::Vector3d(0, 10000000, 15000000));
            gnss_data.sat_pos.push_back(Eigen::Vector3d(-10000000, -10000000, 15000000));

            // 构建带噪声的三维伪距方程
            for(int s = 0; s < gnss_data.sat_pos.size(); s++){
                double geometric_range = (gnss_true_pos - gnss_data.sat_pos[s]).norm();
                gnss_data.pseudoranges.push_back(geometric_range + gnss_clk_bias_m + noise_gnss(gen));
            }

            // 打印日志 (显示随机的时间错位)
            std::cout << "-----------------------------------------------------------------\n";
            std::cout << std::fixed << std::setprecision(3);
            std::cout << "[INFO] [Sensor_IN ] 截取到底层异步硬件量测输入:\n"
                      << "       |- IMU 抵达时间 (s)   :  " << std::setprecision(5) << current_imu_time << "\n"
                      << "       |- GNSS 抵达时间(s)   :  " << std::setprecision(5) << gnss_time 
                      << " (滞后了 " << std::setprecision(2) << random_offset * 1000.0 << " ms)\n"
                      << "       |- 伪距通道 1 (m)     :  " << std::setprecision(3) << gnss_data.pseudoranges[0] << "\n";
                      
            std::cout << "[INFO] [Truth_Ref ] 系统上帝视角绝对三维真值 (基于 GNSS 发生时刻):\n"
                      << "       |- 真实位置   (m)     : [" << std::setw(7) << gnss_true_pos.x() << ", " 
                                                           << std::setw(7) << gnss_true_pos.y() << ", " 
                                                           << std::setw(7) << gnss_true_pos.z() << "]\n";
            
            engine.gnssCallback(gnss_data);
        }
    }
    // 预留时间完成打印
    std::this_thread::sleep_for(std::chrono::seconds(1)); 

    // 结束线程
    fusion_thread.detach(); 
    
    std::cout << "[INFO] [SIL_Simulation] 仿真测试完成，系统退出" << std::endl;
    
    return 0;
}