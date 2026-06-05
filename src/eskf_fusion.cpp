#include "eskf_fusion.h"
#include <iostream>
#include <algorithm>
#include <chrono>
namespace{
    constexpr double WGS84_A = 6378137.0; 
    constexpr double WGS84_E2 = 0.00669437999014;
    constexpr double WGS84_WIE = 7.2921151467e-5;
    constexpr double NORMAL_GRAVITY = 9.80665;

    constexpr double REF_LAT_DEG = 31.15; // 参考纬度
}

ESKF_FusionEngine::ESKF_FusionEngine(
    const NavState& init_state,
    const Eigen::Matrix<double, 16, 1>& initial_variances,
    const Eigen::Matrix<double, 16, 1>& Q_diag
) : current_state_(init_state)
{
    P_ = initial_variances.asDiagonal();
    Q_ = Q_diag.asDiagonal();
}

ESKF_FusionEngine::ESKF_FusionEngine(
    const NavState& init_state,
    const Eigen::Matrix<double, 16, 16>& P_dense,
    const Eigen::Matrix<double, 16, 16>& Q_dense
) : current_state_(init_state), P_(P_dense), Q_(Q_dense) {}

Eigen::Matrix3d ESKF_FusionEngine::skew(const Eigen::Vector3d& vec){
    Eigen::Matrix3d mat;
    mat << 0.0, -vec.z(), vec.y(),
         vec.z(), 0.0, -vec.x(),
        -vec.y(), vec.x(), 0.0;
    return mat;
}

// 多线程
void ESKF_FusionEngine::imuCallback(const IMUFrame& imu_data){
    std::lock_guard<std::mutex> lock(imu_mutex_);
    imu_buffer_.push_back(imu_data);

    while(!imu_buffer_.empty() 
        && (imu_buffer_.back().toSec() - imu_buffer_.front().toSec()) > 5.0){
        imu_buffer_.pop_front();
    }
}

void ESKF_FusionEngine::gnssCallback(const GNSSFrame& gnss_data){
    {
        std::lock_guard<std::mutex> lock(gnss_mutex_);
        gnss_buffer_.push_back(gnss_data);
    }
    fusion_cv.notify_one();
}

// 双指针时间戳对齐
bool ESKF_FusionEngine::alignData(double gnss_time, IMUFrame& result){
    std::lock_guard<std::mutex> lock(imu_mutex_);

    if(imu_buffer_.empty()) return false;
    if(gnss_time < imu_buffer_.front().toSec() 
        || gnss_time > imu_buffer_.back().toSec()) return false;

    // 二分定位
    auto right_it = std::upper_bound(
        imu_buffer_.begin(), imu_buffer_.end(), gnss_time, 
        [](double val, const IMUFrame& frame) {
            return val < frame.toSec();
        }
    );

    if(right_it == imu_buffer_.end() || right_it == imu_buffer_.begin()) {
        return false;
    }

    auto left_it = right_it - 1;
    double t_left = left_it->toSec(), t_right = right_it->toSec();
    double dt = t_right - t_left;
    if(dt < 1e-6) dt = 1e-6;
    double alpha = (gnss_time - t_left) / dt;

    // 插值
    result.timestamp_ns = static_cast<uint64_t>(gnss_time * 1e-9);
    result.acc = (1 - alpha) * left_it->acc + alpha * right_it->acc;
    result.gyro = (1 - alpha) * left_it->gyro + alpha * right_it->gyro;

    return true;

}

void ESKF_FusionEngine::predictIMU(const IMUFrame& imu, double dt){
    if(dt <= 0.0 || dt > 0.1) return;

    double lat_rad = REF_LAT_DEG * M_PI / 180.0;

    double sin_lat = std::sin(lat_rad), cos_lat = std::cos(lat_rad);
    double temp = 1.0 - WGS84_E2 * sin_lat * sin_lat;
    double Rm = WGS84_A * (1.0 - WGS84_E2) / std::pow(temp, 1.5);
    double Rn = WGS84_A / std::sqrt(temp);
    double alt = current_state_.pos.z();

    Eigen::Vector3d omega_ie_n(0.0, WGS84_WIE * cos_lat, WGS84_WIE * sin_lat);

    Eigen::Vector3d omega_en_n(
        -current_state_.vel.y() / (Rm + alt), 
        current_state_.vel.x() / (Rn + alt),
        current_state_.vel.x() * std::tan(lat_rad) / (Rn + alt)
    );

    Eigen::Vector3d omega_in_n = omega_ie_n + omega_en_n;

    // 剥离惯导零偏
    Eigen::Vector3d acc_b = imu.acc - current_state_.ba;
    Eigen::Vector3d gyro_b = imu.gyro - current_state_.bg;

    // 名义状态推演
    Eigen::Matrix3d I3 = Eigen::Matrix3d::Identity();
    current_state_.C_bn = current_state_.C_bn * (I3 + skew(gyro_b) * dt)
        - skew(omega_in_n) * current_state_.C_bn * dt;

    Eigen::Vector3d acc_n = current_state_.C_bn * acc_b;
    Eigen::Vector3d gravity(0, 0, -NORMAL_GRAVITY);
    Eigen::Vector3d coriolis = (2.0 * omega_ie_n + omega_en_n).cross(current_state_.vel);

    current_state_.vel += (acc_n + gravity - coriolis) * dt;
    current_state_.pos += current_state_.vel * dt;

    // 构建状态转移Jacobi F
    Eigen::Matrix<double, 16, 16> F = Eigen::Matrix<double, 16, 16>::Zero();
    // 位置误差微分
    F.block<3, 3>(0, 3) = I3;
    // 速度误差微分
    F.block<3, 3>(3, 6) = -skew(acc_n);
    F.block<3, 3>(3, 12) = -current_state_.C_bn;
    // 姿态误差微分
    F.block<3, 3>(6, 9) = -current_state_.C_bn;
    // 垂直重力梯度补偿
    F(5, 2) = 2.0 * NORMAL_GRAVITY / (WGS84_A + alt);

    // \Phi = I + F * dt
    Eigen::Matrix<double, 16, 16> Phi = Eigen::Matrix<double, 16, 16>::Identity() + F * dt;

    // P 更新
    P_ = Phi * P_ * Phi.transpose() + Q_ * dt;
    
}

void ESKF_FusionEngine::updateGNSS(const GNSSFrame& gnss){
    int num_sats = gnss.pseudoranges.size();

    if (num_sats < 4) {
        std::cout << "[WARN] [ESKF_Engine] 卫星观测数不足 (当前: " << num_sats 
                  << ", 阈值: 4)，量测更新已拒绝. 维持当前等效钟差: " 
                  << current_state_.clock_bias_m << " m" << std::endl;
        return; 
    }

    Eigen::MatrixXd H = Eigen::MatrixXd::Zero(num_sats, 16);
    Eigen::VectorXd Z(num_sats);
    Eigen::MatrixXd R = Eigen::MatrixXd::Identity(num_sats, num_sats) * 1.0;

    for(int i = 0; i < num_sats; i++){
        Eigen::Vector3d delta_pos = current_state_.pos - gnss.sat_pos[i];
        double geom_range_m = delta_pos.norm();
        double expected_pseudorange_m = geom_range_m + current_state_.clock_bias_m;
        Z(i) = gnss.pseudoranges[i] - expected_pseudorange_m;

        H.block<1, 3>(i, 0) = delta_pos.transpose() / geom_range_m;
        H(i, 15) = 1.0;
    }

    // KF 校正
    Eigen::MatrixXd S = H * P_ * H.transpose() + R;
    Eigen::MatrixXd K = P_ * H.transpose() * S.inverse();
    Eigen::VectorXd dx = K * Z;

    // 误差反馈
    current_state_.pos += dx.segment<3>(0);
    current_state_.vel += dx.segment<3>(3);

    Eigen::Vector3d phi = dx.segment<3>(6);
    current_state_.C_bn = current_state_.C_bn * (Eigen::Matrix3d::Identity() + skew(phi));

    current_state_.bg += dx.segment<3>(9);
    current_state_.ba += dx.segment<3>(12);
    current_state_.clock_bias_m += dx(15);

    // 协方差闭环更新
    Eigen::MatrixXd I16 = Eigen::Matrix<double, 16, 16>::Identity();
    P_ = (I16 - K * H) * P_;
}

void ESKF_FusionEngine::fusionThreadLoop(){
    std::cout << "\n======================================================\n"
              << "[ESKF_Engine] 导航滤波引擎初始化完成，进入多传感器同步与监听状态\n"
              << "======================================================" << std::endl;
    double last_imu_time = -1.0;

    while(true){
        GNSSFrame current_gnss;
        bool gnss_arrived = false;

        {
            // 线程睡眠保护：等待GNSS数据
            std::unique_lock<std::mutex> lock(gnss_mutex_);
            gnss_arrived = fusion_cv.wait_for(lock, 
                std::chrono::milliseconds(100),
                [this]{return !gnss_buffer_.empty();}
            );
            if(gnss_arrived){
                current_gnss = gnss_buffer_.front();
                gnss_buffer_.pop_front();
            }
        }

        // 多帧 IMU 循环积分
        if(gnss_arrived){
            // GNSS 正常到达（高频追赶 + 修正）
            bool imu_integrated = false;
            while (true) {
                IMUFrame current_imu;
                {
                    std::lock_guard<std::mutex> lock(imu_mutex_);
                    if(imu_buffer_.empty()) break;
                    if(imu_buffer_.front().toSec() > current_gnss.toSec()) break;

                    current_imu = imu_buffer_.front();
                    imu_buffer_.pop_front();
                }

                if(last_imu_time < 0){
                    last_imu_time = current_imu.toSec();
                    continue;
                }

                double dt = current_imu.toSec() - last_imu_time;
                if(dt > 0.0 && dt < 0.1) {
                    predictIMU(current_imu, dt);
                    imu_integrated = true;
                } else {
                    std::cout << "[ESKF_Engine] 检出 IMU 时间戳异常或严重丢帧 (dt = " 
                              << dt << " s)，当前高频预测推演已跳过." << std::endl;
                }
                last_imu_time = current_imu.toSec();
            }

            if(imu_integrated) {
                updateGNSS(current_gnss);
                std::cout << "[ESKF_Engine] T = " << current_gnss.toSec() << "s GNSS+INS 联合定位 X: " 
                          << current_state_.pos.x() << " Y: " << current_state_.pos.y() << std::endl;
            }
        }
        else{
            // 无 GNSS 纯惯性推算
            bool dr_active = false;
            while(true){
                IMUFrame current_imu;
                {
                    std::lock_guard<std::mutex> lock(imu_mutex_);
                    if(imu_buffer_.empty()) break;
                    
                    current_imu = imu_buffer_.front();
                    imu_buffer_.pop_front();
                }

                if(last_imu_time < 0){
                    last_imu_time = current_imu.toSec();
                    continue;
                }

                double dt = current_imu.toSec() - last_imu_time;

                if(dt > 0.0 && dt < 0.1){
                    predictIMU(current_imu, dt);
                    dr_active = true;
                }
                last_imu_time = current_imu.toSec();
            }

            if (dr_active) {
                std::cout << "[ESKF_Engine] T = " << last_imu_time << "s 纯惯性推算 盲推位置 X: " 
                          << current_state_.pos.x() << " Y: " << current_state_.pos.y() << std::endl;
            }
        }
    }
}
