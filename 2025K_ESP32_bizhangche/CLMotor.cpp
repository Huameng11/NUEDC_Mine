#include "CLMotor.h"
#include "Arduino.h"


CLMotor::CLMotor() {
}
CLMotor::~CLMotor() {
}
void CLMotor::attach(unsigned int in1, unsigned int in2, unsigned int pwm, unsigned int en1, unsigned int en2, double timerinterval){
  _in1=in1;
  _in2=in2;
  _pwm=pwm;
  pinMode(_in1, OUTPUT);
  pinMode(_in2, OUTPUT);
  pinMode(_pwm, OUTPUT);
  m_encoder.begin(en1, en2);
  isAttachedEncoder = 1;
  setTimerInterval(timerinterval);
}

void CLMotor::attachEncoder(unsigned int en1, unsigned int en2,int PPR,double timerinterval) {
  m_encoder.begin(en1, en2);
  setTimerInterval(timerinterval);
  isAttachedEncoder = 1;
}
void CLMotor::setPID(double _kp, double _ki, double _kd) {
  if (_kp > 10) _kp = 10;
  if (_ki > 10) _ki = 10;
  if (_kd > 5) _kd = 5;
  if (_kp < 0) _kp = 0;
  if (_ki < 0) _ki = 0;
  if (_kd < 0) _kd = 0;
  kp = _kp;
  ki = _ki;
  kd = _kd;
}
void CLMotor::setTargetSpeed(double targetspeed) {
  if (targetspeed > 300) targetspeed = 300;
  if (targetspeed < -300) targetspeed = 300;
  targetSpeed = targetspeed;
}
void CLMotor::setTimerInterval(double time) {
  timerInterval = time;
}

void CLMotor::updateSpeed() {
  //MT测速法更新：上一次的编码器中断已经把数据采集了进来，现在需要计算速度
  if (m_encoder.sampleSpeed == 0) {
    angle = m_encoder.encoderThisCount * 360.0 / 1320;
    timerInterval =  (double)m_encoder.timerRelativeCount / 10000000.0;
    if(timerInterval<0.01)timerInterval = 0.02;//避免电机启动时异常值
    speed = m_encoder.encoderRelativeCount * 60.0 / 1320 / timerInterval;
  } else {//如果samplespeed不为0，说明上一个定时器周期没有任何脉冲进入
    speed = 0;
    m_encoder.sampleSpeed = 0;
  }
}
void CLMotor::updateError() {
  speedError = targetSpeed - speed;
  speedErrorDerivative = (speedError - lastSpeedError) / timerInterval;
  speedErrorIntegral += speedError * timerInterval;
  if (speedErrorIntegral > 200) speedErrorIntegral = 200;
  if (speedErrorIntegral < -200) speedErrorIntegral = -200;
  lastSpeedError = speedError;
}
void CLMotor::calculatePID() {
  PIDOutput = kp * speedError + ki * speedErrorIntegral + kd * speedErrorDerivative;
  if (PIDOutput > 255) PIDOutput = 255;
  if (PIDOutput < -255) PIDOutput = -255;
  if (PIDOutput > 0) {
    outPutPwm = PIDOutput;
  } else if (PIDOutput < 0) {
    outPutPwm = PIDOutput;
  } else {
    outPutPwm = 0;
  }
}
void CLMotor::setSpeed(bool direction) {
  digitalWrite(_in1, direction );
  digitalWrite(_in2, !direction);
  analogWrite(_pwm, outPutPwm);
  
}
double CLMotor::getTargetSpeed() {
  return targetSpeed;
}
double CLMotor::getSpeed() {
  return speed;
}
long long CLMotor::getCount() {
  return m_encoder.getCount();
}
int CLMotor::getPWM() {
  return outPutPwm;
}
void CLMotor::update() {
  updateSpeed();
  updateError();
  calculatePID();
 
}
//MT测速添加
void CLMotor::sampleSpeed() {
  m_encoder.sampleSpeed = 1;
}

void CLMotor::setTimerHandle(hw_timer_t* m_timer) {
  m_encoder.timer_H = m_timer;
}