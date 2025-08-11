#ifndef ODOMETRY_H
#define ODOMETRY_H

#include "PinDefinitions.h"
#include "CarControl.h"
#include "MPU6050_tockn.h"

struct Pose {
    double x , y , theta;
};

class Odometry {
public:
    Odometry(CarControl& car, MPU6050& mpu);
    void reset();
    void update(bool isTurningInPlace);
    Pose getPose() const;
    void applyTurnCorrection(double targetAngleRad);

private:
    CarControl& m_car;
    MPU6050& m_mpu;
    Pose m_pose;
    double m_fused_theta = 0.0;
    double m_encoder_only_theta = 0.0;
    long long m_last_left_counts = 0;
    long long m_last_right_counts = 0;
};

#endif