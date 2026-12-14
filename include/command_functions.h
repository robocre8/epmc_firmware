#ifndef COMMAND_FUNCTIONS_H
#define COMMAND_FUNCTIONS_H
#include <Arduino.h>

#include "l298n_motor_control.h"
#include "encoder_setup.h"
#include "adaptive_lowpass_filter.h"
#include "simple_pid_control.h"




float readFloat(const uint8_t* data, uint8_t offset) {
  float v;
  memcpy(&v, &data[offset], sizeof(float));
  return v;
}

const int LED_PIN = 13;

const int num_of_motors = 2;


// motor 0 H-Bridge Connection
int IN1_0 = 6, IN2_0 = 9;
// motor 1 H-Bridge Connection
int IN1_1 = 10, IN2_1 = 11;

MotorControl motor[num_of_motors] = {
  MotorControl(IN1_0, IN2_0), // motor 0
  MotorControl(IN1_1, IN2_1), // motor 1
};



int enc0_clkPin = 2, enc0_dirPin = 4;
int enc1_clkPin = 3, enc1_dirPin = 5;

int enc_ppr[num_of_motors] = {
  1000, 
  1000
}; // encoder pulse per rev

unsigned long enc_stopFreq[num_of_motors] = {
  5000,
  5000
}; // in us

QuadEncoder enc[num_of_motors] = {
  QuadEncoder(enc0_clkPin, enc0_dirPin, enc_ppr[0]), // motor 0 encoder connection
  QuadEncoder(enc1_clkPin, enc1_dirPin, enc_ppr[1]), // motor 1 encoder connection
};


// adaptive lowpass Filter
const int filterOrder = 1;
float cutOffFreq[num_of_motors] = {
  1.5, // motor 0 velocity filter cutoff frequency
  1.5, // motor 1 velocity filter cutoff frequency
};

AdaptiveLowPassFilter velFilter[num_of_motors] = {
  AdaptiveLowPassFilter(filterOrder, cutOffFreq[0]), // motor 0 velocity filter
  AdaptiveLowPassFilter(filterOrder, cutOffFreq[1]), // motor 1 velocity filter
};

float position[num_of_motors] = {
  0.0,
  0.0,
};

float filteredVel[num_of_motors] = {
  0.0,
  0.0,
};

float unfilteredVel[num_of_motors] = {
  0.0,
  0.0,
};


// motor PID parameters
float outMin = -255.0, outMax = 255.0;

float kp[num_of_motors] = {
  0.0,
  0.0,
};

float ki[num_of_motors] = {
  0.0,
  0.0,
};

float kd[num_of_motors] = {
  0.0,
  0.0,
};

float target[num_of_motors] = {
  0.0,
  0.0,
};

float output[num_of_motors] = {
  0.0,
  0.0,
};

SimplePID pidMotor[num_of_motors] = {
  SimplePID(kp[0], ki[0], kd[0], outMin, outMax),
  SimplePID(kp[1], ki[1], kd[1], outMin, outMax),
};


// check if in PID or PWM mode
int pidMode = 0;

int rdir[num_of_motors] = {
  1,
  1,
};

// maximum motor velocity (in rad/sec) that can be commanded
float maxVel[num_of_motors] = {
  10.0,
  10.0,
};

// minimum motor velocity (in rad/sec) that can be commanded
float minVel[num_of_motors] = {
  1.5,
  1.5,
};

// for command timeout.
unsigned long cmdVelTimeoutInterval = 0; // ms -> (1000/sampleTime) hz
unsigned long cmdVelTimeout;

// initial i2cAddress
uint8_t i2cAddress = 0x55;

// for stored initialization and reset
bool firstLoad = false;







//------------ Communication Command IDs --------------//
enum CommandID : uint8_t {
  START_BYTE = 0xAA,
  WRITE_VEL = 0x01,
  WRITE_PWM = 0x02,
  READ_POS = 0x03,
  READ_VEL = 0x04,
  READ_UVEL = 0x05,
  READ_TVEL = 0x06,
  SET_PPR = 0x07,
  GET_PPR = 0x08,
  SET_KP = 0x09,
  GET_KP = 0x0A,
  SET_KI = 0x0B,
  GET_KI = 0x0C,
  SET_KD = 0x0D,
  GET_KD = 0x0E,
  SET_RDIR = 0x0F,
  GET_RDIR = 0x10,
  SET_CUT_FREQ = 0x11,
  GET_CUT_FREQ = 0x12,
  SET_MAX_VEL = 0x13,
  GET_MAX_VEL = 0x14,
  SET_PID_MODE = 0x15,
  GET_PID_MODE = 0x16,
  SET_CMD_TIMEOUT = 0x17,
  GET_CMD_TIMEOUT = 0x18,
  SET_I2C_ADDR = 0x19,
  GET_I2C_ADDR = 0x1A,
  RESET_PARAMS = 0x1B,
  READ_MOTOR_DATA = 0x2A,
  CLEAR_DATA_BUFFER = 0x2C,
  GET_NUM_OF_MOTORS = 0x2D,
};
//---------------------------------------------------//





//--------------- serial and i2c communication functions ----------------//
float writeSpeed(float v0, float v1)
{
  float tVel;
  float targetVel[num_of_motors] = {v0, v1};
  for (int i = 0; i < num_of_motors; i += 1)
  {

    if(targetVel[i] < -minVel[i] || targetVel[i] > minVel[i]){
      tVel = constrain(targetVel[i], -maxVel[i], maxVel[i]);
    } else if(targetVel[i] < -0.1){
      tVel = -minVel[i];
    } else if(targetVel[i] > 0.1){
      tVel = minVel[i];
    } else {
      tVel = 0.0;
    }

    target[i] = (float)rdir[i] * tVel;
  }
  cmdVelTimeout = millis();
  return 1.0;
}

float writePWM(int pwm0, int pwm1)
{
  int pwm[num_of_motors] = {pwm0, pwm1};
  if(pidMode == 0){
    for (int i = 0; i < num_of_motors; i += 1){
      int p = constrain(pwm[i], -255, 255);
      motor[i].sendPWM(rdir[i] * p);
    }
  }
  cmdVelTimeout = millis();
  return 1.0;
}

void readPos(float &pos0, float &pos1)
{  
  float posData[num_of_motors];
  for (int i = 0; i < num_of_motors; i += 1){
    posData[i] = rdir[i] * position[i];
  }
  pos0 = (float)posData[0];
  pos1 = (float)posData[1];
}

void readFilteredVel(float &v0, float &v1)
{
  float velData[num_of_motors];
  for (int i = 0; i < num_of_motors; i += 1){
    velData[i] = (float)rdir[i] * filteredVel[i];
  }
  v0 = (float)velData[0];
  v1 = (float)velData[1];
}

void readUnfilteredVel(float &v0, float &v1)
{
  float velData[num_of_motors];
  for (int i = 0; i < num_of_motors; i += 1){
    velData[i] = (float)rdir[i] * unfilteredVel[i];
  }
  v0 = (float)velData[0];
  v1 = (float)velData[1];
}

void readTargetVel(float &v0, float &v1)
{
  float velData[num_of_motors];
  for (int i = 0; i < num_of_motors; i += 1){
    velData[i] = (float)rdir[i] * target[i];
  }
  v0 = (float)velData[0];
  v1 = (float)velData[1];
}

float setEncoderPPR(int motor_no, float ppr)
{
  if (motor_no<0 || motor_no>num_of_motors-1)
    return 0.0;

  enc_ppr[motor_no] = ppr;
  // storage.begin(params_ns, false);
  // storage.putFloat(ppr_key[motor_no], enc_ppr[motor_no]);
  // storage.end();
  enc[motor_no].setPulsePerRev(enc_ppr[motor_no]);
  return 1.0;
}
float getEncoderPPR(int motor_no)
{
  if (motor_no<0 || motor_no>num_of_motors-1)
    return 1000.0;

  return (float)enc_ppr[motor_no];
}


float setMotorKp(int motor_no, float Kp)
{
  if (motor_no<0 || motor_no>num_of_motors-1)
    return 0.0;

  kp[motor_no] = Kp;
  // storage.begin(params_ns, false);
  // storage.putFloat(kp_key[motor_no], kp[motor_no]);
  // storage.end();
  pidMotor[motor_no].setKp(kp[motor_no]);
  pidMotor[motor_no].begin();
  return 1.0;
}
float getMotorKp(int motor_no)
{
  if (motor_no<0 || motor_no>num_of_motors-1)
    return 0.0;

  return (float)kp[motor_no];
}


float setMotorKi(int motor_no, float Ki)
{
  if (motor_no<0 || motor_no>num_of_motors-1)
    return 0.0;

  ki[motor_no] = Ki;
  // storage.begin(params_ns, false);
  // storage.putFloat(ki_key[motor_no], ki[motor_no]);
  // storage.end();
  pidMotor[motor_no].setKi(ki[motor_no]);
  pidMotor[motor_no].begin();
  return 1.0;
}
float getMotorKi(int motor_no)
{
  if (motor_no<0 || motor_no>num_of_motors-1)
    return 0.0;

  return (float)ki[motor_no];
}


float setMotorKd(int motor_no, float Kd)
{
  if (motor_no<0 || motor_no>num_of_motors-1)
    return 0.0;

  kd[motor_no] = Kd;
  // storage.begin(params_ns, false);
  // storage.putFloat(kd_key[motor_no], kd[motor_no]);
  // storage.end();
  pidMotor[motor_no].setKd(kd[motor_no]);
  pidMotor[motor_no].begin();
  return 1.0;
}
float getMotorKd(int motor_no)
{
  if (motor_no<0 || motor_no>num_of_motors-1)
    return 0.0;

  return (float)kd[motor_no];
}


float setRdir(int motor_no, float dir)
{
  if (motor_no<0 || motor_no>num_of_motors-1)
    return 0.0;

  if (dir >= 0)
    rdir[motor_no] = 1;
  else
    rdir[motor_no] = -1;

  // storage.begin(params_ns, false);
  // storage.putInt(rdir_key[motor_no], rdir[motor_no]);
  // storage.end();

  return 1.0;
}
float getRdir(int motor_no)
{
  if (motor_no<0 || motor_no>num_of_motors-1)
    return 1.0;

  return (float)rdir[motor_no];
}



float setCutoffFreq(int motor_no, float f0)
{
  if (motor_no<0 || motor_no>num_of_motors-1)
    return 0.0;

  cutOffFreq[motor_no] = f0;
  // storage.begin(params_ns, false);
  // storage.putFloat(cf_key[motor_no], cutOffFreq[motor_no]);
  // storage.end();
  velFilter[motor_no].setCutOffFreq(cutOffFreq[motor_no]);
  return 1.0;
}
float getCutoffFreq(int motor_no)
{
  if (motor_no<0 || motor_no>num_of_motors-1)
    return 2.5;

  return (float)cutOffFreq[motor_no];
}



float setMaxVel(int motor_no, float max_vel)
{
  if (motor_no<0 || motor_no>num_of_motors-1)
    return 0.0;

  maxVel[motor_no] = fabs(max_vel);
  // storage.begin(params_ns, false);
  // storage.putFloat(maxVel_key[motor_no], maxVel[motor_no]);
  // storage.end();
  return 1.0;
}
float getMaxVel(int motor_no)
{
  if (motor_no<0 || motor_no>num_of_motors-1)
    return 10.0;

  return (float)maxVel[motor_no];
}



float setPidModeFunc(int mode)
{
  if (mode == 0)
  {
    pidMode = 0;
    for (int i = 0; i < num_of_motors; i += 1){
      motor[i].sendPWM(0);
      pidMotor[i].begin();
    }
    return 1.0;
  }
  else if (mode == 1)
  {
    pidMode = 1;
    for (int i = 0; i < num_of_motors; i += 1){
      motor[i].sendPWM(0);
      pidMotor[i].begin();
    }
    return 1.0;
  }
  else
  {
    return 0.0;
  }
}
float getPidModeFunc()
{
  if (pidMode == 1) return 1.0;
  else return 0.0;
}


float setCmdTimeout(int timeout_ms)
{
  unsigned long cmdTimeout = timeout_ms;
  if (cmdTimeout < 100)
  {
    cmdVelTimeoutInterval = 0;
  }
  else
  {
    cmdVelTimeoutInterval = cmdTimeout;
  }
  cmdVelTimeout = millis();
  return 1.0;
}
float getCmdTimeout()
{
  return (float)(cmdVelTimeoutInterval);
}


float clearDataBuffer()
{
  for (int i = 0; i < num_of_motors; i += 1)
  {
    enc[i].clearTickCounts();
    filteredVel[i] = 0.0;
    unfilteredVel[i] = 0.0;
    target[i] = 0.0;
    velFilter[i].clear();
    pidMotor[i].begin();
  }
  return 1.0;
}


float triggerResetParams()
{
  // storage.begin(params_ns, false);
  // firstLoad = true;
  // storage.putBool(firstLoad_key, firstLoad);
  // storage.end();
  // reload to reset
  // loadStoredParams();
  return 1.0;
}


float getNumOfMotors()
{
  return (float)num_of_motors;
}


float setI2cAddress(int address)
{
  if((address <= 0) || (address > 255)){
    return 0.0;
  }
  else {
    i2cAddress = (uint8_t)address;
    return 1.0;
  }
}
float getI2cAddress()
{
  return (float)i2cAddress;
}
//-------------------------------------------------------------------//



#endif