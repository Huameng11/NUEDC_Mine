#include "Odometry.h"

Odometry::Odometry(CarControl& car, MPU6050& mpu) : m_car(car), m_mpu(mpu) {}

void Odometry::reset() {
    m_pose.x = 0.0;
    m_pose.y = 0.0;
    m_pose.theta = 0.0;
    m_fused_theta = 0.0;
    m_encoder_only_theta = 0.0;
    m_last_left_counts = m_car.getLeftCount();
    m_last_right_counts = m_car.getRightCount();
}

Pose Odometry::getPose() const {
    return m_pose;
}
void Odometry::applyTurnCorrection(double targetAngleRad) {
    // 原地转向完成后，小车中心会向后偏移，这里进行补偿。
    // js一个沿当前方向的位移，这个位移大小等于车中心到后轮轴的距离。
    m_pose.x += BODY_LENGTH* cos(targetAngleRad);
    m_pose.y += BODY_LENGTH * sin(targetAngleRad);
    Serial.println("原地转向完成，已执行位置补偿。");
}
void Odometry::update(bool isTurningInPlace) {
    long long current_left_counts = m_car.getLeftCount();
    long long current_right_counts = m_car.getRightCount();
    long long delta_left_counts = current_left_counts - m_last_left_counts;
    long long delta_right_counts = current_right_counts - m_last_right_counts;
    m_last_left_counts = current_left_counts;
    m_last_right_counts = current_right_counts;

    double dist_left = (double)delta_left_counts / ENCODER_COUNTS_PER_REVOLUTION * WHEEL_CIRCUMFERENCE;
    double dist_right = (double)delta_right_counts / ENCODER_COUNTS_PER_REVOLUTION * WHEEL_CIRCUMFERENCE;

    double delta_theta_encoder = (dist_right - dist_left) / WHEEL_BASE;
    m_encoder_only_theta += delta_theta_encoder;
    if (m_encoder_only_theta > PI) m_encoder_only_theta -= 2 * PI;
    if (m_encoder_only_theta < -PI) m_encoder_only_theta += 2 * PI;

    double gyro_z_rate_dps = m_mpu.getGyroZ();
    double gyro_z_rate_radps = gyro_z_rate_dps * PI / 180.0;

  


    m_fused_theta = FILTER_ALPHA * (m_fused_theta + gyro_z_rate_radps * TIME_INTERVAL) + (1.0 - FILTER_ALPHA) * m_encoder_only_theta;
    if (m_fused_theta > PI) m_fused_theta -= 2 * PI;
    if (m_fused_theta < -PI) m_fused_theta += 2 * PI;
    m_pose.theta = m_fused_theta;

    if (!isTurningInPlace) {
        double delta_distance = (dist_left + dist_right) / 2.0;
        m_pose.x += delta_distance * cos(m_pose.theta);
        m_pose.y += delta_distance * sin(m_pose.theta);
    }

}