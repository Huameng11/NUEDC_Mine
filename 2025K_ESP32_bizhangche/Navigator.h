#ifndef NAVIGATOR_H
#define NAVIGATOR_H

#include "PinDefinitions.h"
#include "CarControl.h"
#include "Odometry.h"
#include "AnglePIDController.h"

// 导航模式枚举 >>>
enum NavMode {
    MODE_IDLE,
    MODE_AXIS_ALIGNED,     // 模式1: 轴对齐 (先X后Y)
    MODE_DIRECT_TO_GOAL    // 模式2: 直达目标 (斜着走)
};
enum RobotState {
    IDLE,
    // 轴对齐模式的状态
    DRIVING_TO_X,
    STOPPING_BEFORE_TURN,
    TURNING_90_DEGREES,
    STOPPING_AFTER_TURN,
    DRIVING_TO_Y,
    // 直达目标模式的状态
    TURNING_TO_GOAL,
    DRIVING_TO_GOAL,
    //绕圈状态
    ARC_CIRCLING, 
    // 通用结束状态
    MISSION_COMPLETE
};

class Navigator {
public:
    Navigator(CarControl& car, Odometry& odometry);
    void init();
    void startAxisAligned(double targetX, double targetY);//先x后y
    void startDirectToGoal(double targetX, double targetY);//先转向后直行，斜线
    // 路径导航启动函数 >>>
    void startPathNavigation(const Pose path[], int num_points);
    void executeArcCircling();//圆弧绕圈
    void update();
    RobotState getState() const;

private:
    // 两个独立的状态机更新函数 >>>
    void updateAxisAligned();
    void updateDirectToGoal();
    // 用于路径导航的辅助函数 >>>
    void setupNextWaypoint();
    void driveStraight(double targetHeadingRad);
    int PWM_Limit(int IN, int max, int min);

    CarControl& m_car;
    Odometry& m_odometry;
    // 导航模式变量 >>>
    NavMode m_navMode = MODE_IDLE;
    RobotState m_currentState = IDLE;
    double m_navTargetX = 0.0, m_navTargetY = 0.0;
    unsigned long m_stopTimer = 0;
    // 用于存储当前导航阶段的目标航向角 (弧度) >>>
    double m_targetHeadingRad = 0.0;
    // 用于存储路径的成员变量 >>>
    Pose m_path[MAX_WAYPOINTS];
    int m_path_size = 0;
    int m_current_waypoint_index = 0;
    // 用于存储当前导航路段的起始位姿 >>>
    Pose m_leg_start_pose; 
    //// 用于圆弧绕圈的参数 >>>
    double m_circling_start_angle; // 记录开始绕圈时的角度
    bool m_has_made_half_turn;     // 确保转了至少半圈
    unsigned long m_turn_start_time = 0; // 用于记录转向开始的时间戳

    AnglePIDController m_anglePID;
    AnglePIDController m_headingPID;
};

#endif