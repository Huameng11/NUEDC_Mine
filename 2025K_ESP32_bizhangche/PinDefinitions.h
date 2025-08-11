#ifndef PinDefinitions_h
#define PinDefinitions_h

#include "Arduino.h"
//iic
#define MPU_SDA 42 // 请根据您的接线修改
#define MPU_SCL 41 // 请根据您的接线修改
// 定义电机控制引脚
const int PWMA = 7;
const int AIN1 = 16;
const int AIN2 = 15;
const int PWMB = 10;
const int BIN1 = 3;
const int BIN2 = 9;
const int STBY = 23;
// 编码器输出引脚
const int E1_A= 11;
const int E1_B = 12;
const int E2_A = 14;
const int E2_B = 13;

#define K230_RX_PIN 18 // 连接到K230的TX
#define K230_TX_PIN 17 // 连接到K230的RX

// 定义声光报警器引脚
const int led = 4;
const int beer = 2;

// 定义功能按键引脚
//int buttonPins[4] = {35, 13, 14, 25};
// --- OLED屏幕设置 ---
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET    -1

// --- 三个独立的按钮引脚定义 ---
const int BUTTON_CYCLE_PIN = 6;    // 循环键
const int BUTTON_CONFIRM_PIN = 5;  // 确认键
const int BUTTON_START_PIN = 4;    // 启动键

//全局变量////////////////////////////////////
// --- 2. 物理常量 ---
const double WHEEL_DIAMETER = 0.065;  //轮直径
const double WHEEL_BASE = 0.136; //车宽，轮间距
const double BODY_LENGTH=0.15; //车长
const int ENCODER_COUNTS_PER_REVOLUTION = 1040;//PPR
const double WHEEL_CIRCUMFERENCE = WHEEL_DIAMETER * PI;//轮周长


// --- 3. 算法和控制参数 ---
const double TIME_INTERVAL = 0.02; // 控制周期 (秒)
const double FILTER_ALPHA = 1.0;  // 互补滤波器系数

// 转向PID参数
const double KP_ANGLE = 10;  //转的慢或转不了90度 +1
const double KI_ANGLE = 0.9; 
const double KD_ANGLE = 0.15;//转完后 晃  +0.01

// 直线保持PID参数
const double KP_HEADING = 200; // 走歪了 +20
const double KI_HEADING = 0.1;  // 需要根据实际情况调试
const double KD_HEADING = 0.1;  // 走直线晃 +0.1

// 速度和PWM限制
const int MIN_START_PWM = 50;
const int MAX_TURN_PWM = 120;
const int MAX_DRIVE_PWM = 120;
const int TARGET_DRIVE_PWM = 70; // 直行基础PWM

// 导航逻辑参数
const int MAX_WAYPOINTS = 10;      // 路径点最大数量
const int STOP_DURATION_MS = 200;
const double DISTANCE_TOLERANCE = 0.3;
const double ANGLE_TOLERANCE = 3;
const unsigned long TURN_TIMEOUT_MS = 500; // 转向超时时间 (5秒)
const double MIN_ANGLE_FOR_CORRECTION = 20; 

// TASK6 长按时间定义 (毫秒) ---
const unsigned long LONG_PRESS_1_MS = 2000; // 2秒
const unsigned long LONG_PRESS_2_MS = 4000; // 4秒
const unsigned long LONG_PRESS_3_MS = 6000; // 6秒
const unsigned long SHORT_PRESS_MS = 500;   // 短按阈值，小于500ms算短按

#endif