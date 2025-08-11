#ifndef ANGLE_PID_CONTROLLER_H
#define ANGLE_PID_CONTROLLER_H

#include <math.h>

class AnglePIDController {
public:
    // 构造函数
    AnglePIDController();

    // 设置PID的三个增益 (Kp, Ki, Kd)
    void setPID(double kp, double ki, double kd);

    // 设置期望的目标角度 (单位: 度)
    void setTargetAngle(double targetAngleDegrees);

    // 根据当前的实际角度 (单位: 弧度) 计算PID输出值
    // 返回一个用于调整电机PWM的修正值
    double calculate(double currentAngleRadians);

    // 重置控制器内部状态
    void reset();

    // 检查是否已在容差范围内到达目标角度
    bool atTarget(double currentAngleRadians, double toleranceDegrees = 1.0);

private:
    double _kp, _ki, _kd;          // PID 增益
    double _targetAngleRadians;    // 目标角度 (内部使用弧度)
    double _integral;              // 积分项累计值
    double _previous_error;        // 上一次的误差
    unsigned long _last_time;      // 上一次计算的时间戳
    double _timeintervai=0.02;
};

#endif // ANGLE_PID_CONTROLLER_H