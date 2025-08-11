#include "AnglePIDController.h"
#include <Arduino.h> // 需要使用 millis() 和 PI 常量

AnglePIDController::AnglePIDController() {
    // 构造函数中初始化所有变量
    _kp = 0;
    _ki = 0;
    _kd = 0;
    reset();
}

void AnglePIDController::setPID(double kp, double ki, double kd) {
    _kp = kp;
    _ki = ki;
    _kd = kd;
}

void AnglePIDController::setTargetAngle(double targetAngleDegrees) {
    // 将输入的目标角度从 "度" 转换为 "弧度" 以便内部计算
    _targetAngleRadians = targetAngleDegrees * PI / 180.0;
    reset(); // 为新的目标重置控制器状态
}

void AnglePIDController::reset() {
    _integral = 0.0;
    _previous_error = 0.0;
    _last_time = millis(); // 初始化时间
}

bool AnglePIDController::atTarget(double currentAngleRadians, double toleranceDegrees) {
    double toleranceRadians = toleranceDegrees * PI / 180.0;
    double error = _targetAngleRadians - currentAngleRadians;
    
    // 将误差归一化到 [-PI, PI] 区间，以处理角度环绕问题
    error = atan2(sin(error), cos(error));
    
    return fabs(error) < toleranceRadians;
}

double AnglePIDController::calculate(double currentAngleRadians) {
    unsigned long current_time = millis();
    double dt = _timeintervai; // 时间差 (秒) 

    // 如果时间没有变化，则不进行计算，防止除以零
    if (dt == 0) {
        return _kp * _previous_error + _ki * _integral;
    }

    // 计算误差。这是角度PID最关键的部分，必须找到到达目标的最短路径。
    // 例如，从 350度 转到 10度，应该是转 +20度，而不是 -340度。
    // atan2(sin(error), cos(error)) 这个技巧可以完美地处理这种角度环绕问题。
    double error = _targetAngleRadians - currentAngleRadians;
    error = atan2(sin(error), cos(error));

    // P (Proportional) - 比例项
    double P = _kp * error;

    // I (Integral) - 积分项 (附带一个简单的抗积分饱和处理)
    _integral += error * dt;
    _integral = constrain(_integral, -100, 100);
    double I = _ki * _integral;

    // D (Derivative) - 微分项
    double D = _kd * (error - _previous_error) / dt;

    // 计算总输出
    double output = P + I + D;

    // 保存当前状态，为下一次循环做准备
    _previous_error = error;
    _last_time = current_time;

    return output;
}