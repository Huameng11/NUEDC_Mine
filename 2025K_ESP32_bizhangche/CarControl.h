#ifndef CarControl_h
#define CarControl_h

#include "Arduino.h"
#include "Encoder.h"
#include "CLMotor.h"
class CarControl {
  public:
    // 构造函数，初始化电机控制引脚,包括编码器引脚
    CarControl(int pwma, int ain1, int ain2, int pwmb, int bin1, int bin2, 
      int e1a,int e1b,int e2a,int e2b,int ppr,double timeInterval);
    
    // 初始化函数，设置引脚模式和初始状态
    void begin();
    
    // 控制小车前进
    void moveForward(int speed);
    
    // 控制小车后退
    void moveBackward(int speed);
    
    // 控制小车左转
    void turnLeft(int speed);
    
    // 控制小车右转
    void turnRight(int speed);    
    
    // 设置小车速度
    void setSpeed(int speedA,int speedB);
    // 设置PID参数和速度（同时控制两个电机）
    void setPIDSpeed(double kp, double ki, double kd, double speedA, double speedB);
    // 更新控制（需要定期调用）
    void update();
    
    // 获取当前速度
    double getLeftSpeed();
    double getRightSpeed();
    
    // 获取当前PWM值
    int getLeftPWM();
    int getRightPWM();

    // 获取当前编码器数值
    long long getLeftCount();
    long long getRightCount();

    //设置编码器的高频定时器指针
    void setTimerHandle(hw_timer_t* m_timer);
  private:
    int _pwma, _ain1, _ain2, _pwmb, _bin1, _bin2, _e1a,_e1b,_e2a,_e2b,_ppr;
    double _timeInterval;
    CLMotor LeftMotor,RightMotor;
};

#endif