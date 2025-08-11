#ifndef CLMotor_H
#define CLMotor_H
#include "Encoder.h"


class CLMotor{
  public:
  CLMotor();
  ~CLMotor();
  void attach(unsigned int in1,unsigned int in2,unsigned int pwm,unsigned int en1,unsigned int en2,double timerinterval);
  void attachMotor(unsigned int in1,unsigned int in2,unsigned int pwm);
  void attachEncoder(unsigned int en1,unsigned int en2,int PPR,double timerinterval);
  void setPID(double _kp,double _ki,double _kd);
  void setTargetSpeed(double targetspeed);
  void setTimerInterval(double time);
  void invertDirection();
  void updateSpeed();
  void updateError();
  void calculatePID();
  void setSpeed(bool direction) ;
  double getTargetSpeed();
  double getSpeed();
  long long getCount();
  void update();
  int getPWM();
  //MT测速添加
  //设置采样标记
  void sampleSpeed();
  //设置编码器的高频定时器指针
  void setTimerHandle(hw_timer_t* m_timer);
  Encoder m_encoder;
  double kp = 2;
  double ki = 0;
  double kd = 0;
  int outPutPwm=0;
  long long encoderCount;
  private:
  int _in1,_in2,_pwm;
  int PPR;
  long long encoderLastCount;
  bool isAttachedMotor = 0;
  bool isAttachedEncoder = 0;
  double angle;
  double speed;
  double targetSpeed;
  double lastSpeed;
  double lastSpeedError;
  double speedError;
  double speedErrorDerivative;
  double speedErrorIntegral;
  double timerInterval = 0.05;
  double PIDOutput;
  int PWMValue;
};

#endif
