#pragma once

#include <Eigen/Dense>
#include <vector>
#include <deque>
#include <mutex>
#include <condition_variable>
#include <cstdint>

struct IMUFrame{
    uint64_t timestamp_ns; // 物理时间戳：纳秒
    Eigen::Vector3d acc; //比力
    Eigen::Vector3d gyro; //角速度

    double toSec() const {
        return static_cast<double>(timestamp_ns) / 1e9;
    }
};

struct GNSSFrame{
    uint64_t timestamp_ns; // 物理时间戳：纳秒
    std::vector<double> pseudoranges; // 伪距
    std::vector<Eigen::Vector3d> sat_pos; // 卫星三维坐标

    double toSec() const {
        return static_cast<double>(timestamp_ns) / 1e9;
    }
};

struct NavState{
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    Eigen::Vector3d pos;
    Eigen::Vector3d vel;
    Eigen::Matrix3d C_bn;
    Eigen::Vector3d bg;
    Eigen::Vector3d ba;
    double clock_bias_m;
};

class ESKF_FusionEngine {
public:
    ESKF_FusionEngine(
        const NavState& init_state, 
        const Eigen::Matrix<double, 16, 1>& initial_variances, 
        const Eigen::Matrix<double, 16, 1>& Q_diag
    );
    ESKF_FusionEngine(
        const NavState& init_state,
        const Eigen::Matrix<double, 16, 16>& P_dense,
        const Eigen::Matrix<double, 16, 16>& Q_dense
    ) ;
    // 回调接口
    void imuCallback(const IMUFrame& imu_data);
    void gnssCallback(const GNSSFrame& gnss_data);

    // 多线程解算主循环
    void fusionThreadLoop();

private:
    // 线程
    std::deque<IMUFrame> imu_buffer_;
    std::mutex imu_mutex_;

    std::deque<GNSSFrame> gnss_buffer_;
    std::mutex gnss_mutex_;
    std::condition_variable fusion_cv;

    // 核心滤波器状态与矩阵
    NavState current_state_;
    Eigen::Matrix<double, 16, 16> P_;
    Eigen::Matrix<double, 16, 16> Q_;

    bool alignData(double gnss_time, IMUFrame& result);
    void predictIMU(const IMUFrame& imu, double dt);
    void updateGNSS(const GNSSFrame& gnss);

    Eigen::Matrix3d skew(const Eigen::Vector3d& vec);
};
