#include "HardwareSerial.h"
#include "Navigator.h"

Navigator::Navigator(CarControl& car, Odometry& odometry) : m_car(car), m_odometry(odometry) {}

void Navigator::init() {
    m_anglePID.setPID(KP_ANGLE, KI_ANGLE, KD_ANGLE);
    m_headingPID.setPID(KP_HEADING, KI_HEADING, KD_HEADING);
}

// 启动函数1：轴对齐模式
void Navigator::startAxisAligned(double targetX, double targetY) {
  if (m_navMode == MODE_IDLE) {
    m_navTargetX = targetX;
    m_navTargetY = targetY;
    m_odometry.reset();
    m_anglePID.reset();
    m_headingPID.reset();
    m_navMode = MODE_AXIS_ALIGNED;
    m_currentState = DRIVING_TO_X;
    Serial.println("任务开始: 轴对齐导航! State -> DRIVING_TO_X");
  }
}
// 启动函数2：直达目标模式
void Navigator::startDirectToGoal(double targetX, double targetY) {
  if (m_navMode == MODE_IDLE) {
    m_navTargetX = targetX;
    m_navTargetY = targetY;
    m_odometry.reset();
    m_anglePID.reset();
    m_headingPID.reset();
    m_navMode = MODE_DIRECT_TO_GOAL;
    
    double targetAngle = atan2(m_navTargetY, m_navTargetX);
    // 在这里记录下目标航向 >>>
    m_targetHeadingRad = targetAngle; 
    m_anglePID.setTargetAngle(targetAngle * 180.0 / PI);
    m_currentState = TURNING_TO_GOAL;
    Serial.println("任务开始: 直达目标导航! State -> TURNING_TO_GOAL");
  }
}
// 路径导航的启动函数 >>>
void Navigator::startPathNavigation(const Pose path[], int num_points) {
    if (m_navMode == MODE_IDLE && num_points > 0 && num_points <= MAX_WAYPOINTS) {
        // 复制路径点
        m_path_size = num_points;
        for (int i = 0; i < m_path_size; i++) {
            m_path[i] = path[i];
        }
        
        m_odometry.reset(); // 重置里程计
        m_current_waypoint_index = 0; // 从第一个点开始
        m_navMode = MODE_DIRECT_TO_GOAL; // 路径导航使用直达模式
        
        Serial.println("路径导航任务开始!");
        setupNextWaypoint(); // 设置并开始导航至第一个路径点
    }
}
// 设置下一个路径点的辅助函数 >>>
void Navigator::setupNextWaypoint() {
  //记录当前位置，作为下一段路径的起点
    m_leg_start_pose = m_odometry.getPose();
    Pose currentPose = m_odometry.getPose();
    Pose& targetPoint = m_path[m_current_waypoint_index];

    double dx = targetPoint.x - currentPose.x;
    double dy = targetPoint.y - currentPose.y;
    
    m_targetHeadingRad = atan2(dy, dx);

    m_anglePID.reset();
    m_headingPID.reset();
    m_anglePID.setTargetAngle(m_targetHeadingRad * 180.0 / PI);

    m_currentState = TURNING_TO_GOAL;
    m_turn_start_time = millis(); 
    Serial.print("正在导航至路径点 #");
    Serial.print(m_current_waypoint_index);
    Serial.print(" (X:");
    Serial.print(targetPoint.x);
    Serial.print(", Y:");
    Serial.print(targetPoint.y);
    Serial.println(")");
}

RobotState Navigator::getState() const {
    return m_currentState;
}

// 主更新函数，只负责分发任务
void Navigator::update() {
    bool isTurning = (m_currentState == TURNING_90_DEGREES || m_currentState == TURNING_TO_GOAL);
    m_odometry.update(isTurning);
    if (m_navMode == MODE_AXIS_ALIGNED) {
        updateAxisAligned();
    } else if (m_navMode == MODE_DIRECT_TO_GOAL) {
        switch(m_currentState) {
          case TURNING_TO_GOAL:
          case DRIVING_TO_GOAL:
              updateDirectToGoal(); break;
          case ARC_CIRCLING:
              executeArcCircling(); break;
          default: m_car.setSpeed(0, 0); break;
        }
        

    }

}
// 私有函数1：处理轴对齐状态机
void Navigator::updateAxisAligned() {
    Pose currentPose = m_odometry.getPose();
    switch (m_currentState) {
        case DRIVING_TO_X:
            if (fabs(m_navTargetX - currentPose.x) < DISTANCE_TOLERANCE) {
                m_car.setSpeed(0, 0); m_currentState = STOPPING_BEFORE_TURN; m_stopTimer = millis();
            } else { driveStraight(0.0); }
            break;
        case STOPPING_BEFORE_TURN:
            if (millis() - m_stopTimer > STOP_DURATION_MS) {
                m_odometry.reset(); m_anglePID.reset(); m_anglePID.setTargetAngle(90.0);
                m_currentState = TURNING_90_DEGREES;
            }
            break;
        case TURNING_90_DEGREES:
             if (m_anglePID.atTarget(currentPose.theta, ANGLE_TOLERANCE)) {
                m_car.setSpeed(0, 0); m_currentState = STOPPING_AFTER_TURN; m_stopTimer = millis();
            } else {
                // ... (原地转向逻辑) ...
                double turnCorrection = m_anglePID.calculate(currentPose.theta);
                int pid_out = PWM_Limit(turnCorrection, 100, -100);
                int drive_pwm = 0;
                if (pid_out != 0) {
                    drive_pwm = map(abs(pid_out), 1, 100, MIN_START_PWM, MAX_TURN_PWM);
                    if (pid_out < 0) drive_pwm = -drive_pwm;
                }
                m_car.setSpeed(-drive_pwm, drive_pwm);
            }
            break;
        case STOPPING_AFTER_TURN:
            if (millis() - m_stopTimer > STOP_DURATION_MS) { m_currentState = DRIVING_TO_Y; }
            break;
        case DRIVING_TO_Y:
            if (fabs(m_navTargetY - currentPose.y) < DISTANCE_TOLERANCE) {
                m_car.setSpeed(0, 0); m_currentState = MISSION_COMPLETE; m_navMode = MODE_IDLE;
                Serial.println("轴对齐任务完成!");
            } else { driveStraight(PI / 2.0); }
            break;
        case MISSION_COMPLETE:
             m_car.setSpeed(0, 0);
             break;
    }
}

// 私有函数2：处理直达目标状态机
void Navigator::updateDirectToGoal() {
  Pose currentPose = m_odometry.getPose(); 
  Serial.print("x:");
  Serial.print(String(currentPose.x));
  Serial.print("the:");
  Serial.println(String(currentPose.theta));
  switch (m_currentState) {
    case TURNING_TO_GOAL:
      { // 使用花括号创建一个新的作用域
        // 计算转向角度变化量
        double turnAngle = m_targetHeadingRad - m_leg_start_pose.theta;
        turnAngle = atan2(sin(turnAngle), cos(turnAngle)); // 归一化到[-PI, PI]
        bool isSignificantTurn = fabs(turnAngle) > (MIN_ANGLE_FOR_CORRECTION * PI / 180.0);

        // 检查是否超时
        if (millis() - m_turn_start_time > TURN_TIMEOUT_MS) {
          Serial.println("!!! 警告: 转向超时，强制进入下一步 !!!");
          m_car.setSpeed(0, 0);
          if (isSignificantTurn) {
              m_odometry.applyTurnCorrection(m_targetHeadingRad);
          }
          m_currentState = DRIVING_TO_GOAL; // 无论如何都切换状态
          break;
        }

        // 检查是否已到达目标角度
        if (m_anglePID.atTarget(currentPose.theta, ANGLE_TOLERANCE)) {
          m_car.setSpeed(0, 0);
          if (isSignificantTurn) {
              m_odometry.applyTurnCorrection(m_targetHeadingRad);
          } else {
              Serial.println("微小转向，跳过位置补偿。");
          }
          m_currentState = DRIVING_TO_GOAL; // 无论如何都切换状态
        } else {
          // ... (原地转向逻辑) ...
          double turnCorrection = m_anglePID.calculate(currentPose.theta);
          int pid_out = PWM_Limit(turnCorrection, 100, -100);
          int drive_pwm = 0;
          if (pid_out != 0) {
            drive_pwm = map(abs(pid_out), 1, 100, MIN_START_PWM, MAX_TURN_PWM);
            if (pid_out < 0) drive_pwm = -drive_pwm;
          }
          m_car.setSpeed(-drive_pwm, drive_pwm);
        }
      }
      break;
    case DRIVING_TO_GOAL:
      {
        // 获取当前的目标点
        Pose& targetPoint = m_path[m_current_waypoint_index];
        double dx = targetPoint.x - currentPose.x;
        double dy = targetPoint.y - currentPose.y;
        double distance_to_target = sqrt(dx*dx + dy*dy);
        // 定义路径向量 (从路段起点 -> 目标点)
        double path_dx = targetPoint.x - m_leg_start_pose.x;
        double path_dy = targetPoint.y - m_leg_start_pose.y;
        //  计算点积
        double dot_product = path_dx * dx + path_dy * dy;     
        if ((distance_to_target < DISTANCE_TOLERANCE) && (dot_product <= 0)) {
          m_car.setSpeed(0, 0);
          if (targetPoint.theta == 1.0) { // <<< 检查是否为绕圈指令
            Serial.println("到达目标点，开始执行圆弧绕圈...");
            m_currentState = ARC_CIRCLING;
            m_circling_start_angle = m_odometry.getPose().theta; // 记录起始角度
            m_has_made_half_turn = false; // 重置半圈标志
          } else {
              Serial.print("已到达路径点 #");
              Serial.println(m_current_waypoint_index);

              // 检查是否还有下一个路径点
              if (m_current_waypoint_index < m_path_size - 1) {
                  m_current_waypoint_index++; // 索引指向下一个点
                  setupNextWaypoint();        // 开始导航到下一个点
              } else {
                  // 所有点都已完成
                  m_currentState = MISSION_COMPLETE;
                  m_navMode = MODE_IDLE; ///没改
                  Serial.println("所有路径点已完成!");
              }
          }
        } else {
          driveStraight(m_targetHeadingRad);
        }
      }
      break;
    case MISSION_COMPLETE:
      m_car.setSpeed(0, 0);
      break;
  }
}
// <<< 新增的核心逻辑：执行圆弧绕圈 >>>
void Navigator::executeArcCircling() {
    // 设置差速，例如内轮慢速，外轮常速，形成一个圆弧
    m_car.setSpeed(int(TARGET_DRIVE_PWM/3), int(TARGET_DRIVE_PWM*2));

    Pose currentPose = m_odometry.getPose();
    double angle_diff = currentPose.theta - m_circling_start_angle;
    // 将角度差归一化到[-PI, PI]，处理环绕问题
    angle_diff = atan2(sin(angle_diff), cos(angle_diff)); 
    Serial.println(String(angle_diff));
    // 检查是否已经转了超过180度(PI)，如果是，设置标志位
    if (abs(angle_diff) > PI * 0.9) { // 用0.9作为乘数，避免边界问题
        m_has_made_half_turn = true;
    }

    // 判断绕圈是否完成：必须已经转了半圈以上，并且当前角度已经回到了起始角度附近
    if (m_has_made_half_turn && abs(angle_diff) < (ANGLE_TOLERANCE * PI / 180.0)) {
        Serial.println("圆弧绕圈完成!");
        m_car.setSpeed(0, 0);
        //delay(100); // 短暂停止

        if (m_current_waypoint_index < m_path_size - 1) {
            m_current_waypoint_index++;
            setupNextWaypoint();
        } else {
            m_currentState = MISSION_COMPLETE;
            Serial.println("所有路径点已完成!");
        }
    }
}
void Navigator::driveStraight(double targetHeadingRad) {
    m_headingPID.reset();
    Pose currentPose = m_odometry.getPose();
    m_headingPID.setTargetAngle(targetHeadingRad * 180.0 / PI);
    double heading_correction = m_headingPID.calculate(currentPose.theta);
    int left_pwm = TARGET_DRIVE_PWM - (int)heading_correction;
    int right_pwm = TARGET_DRIVE_PWM + (int)heading_correction;
    left_pwm = PWM_Limit(left_pwm, MAX_DRIVE_PWM, -MAX_DRIVE_PWM);
    right_pwm = PWM_Limit(right_pwm, MAX_DRIVE_PWM, -MAX_DRIVE_PWM);
    Serial.printf("[lpwm] lpwm: %d, rpwm: %d\n", 
                  left_pwm, 
                  right_pwm);
    m_car.setSpeed(left_pwm, right_pwm);

}

int Navigator::PWM_Limit(int IN, int max, int min) {
    if (IN > max) return max;
    if (IN < min) return min;
    return IN;
}