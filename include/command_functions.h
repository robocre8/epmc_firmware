#ifndef COMMAND_FUNCTIONS_H
#define COMMAND_FUNCTIONS_H

#include <Arduino.h>
#include <EEPROM.h>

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

float enc_ppr[num_of_motors] = {
  1000.0, 
  1000.0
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
  2.5, // motor 0 velocity filter cutoff frequency
  2.5, // motor 1 velocity filter cutoff frequency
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
int i2cAddress = 85; //0x55

// for stored initialization and reset
float firstLoad = 0.0;

bool motor_is_commanded = false;







//--------------- eeprom storrage address 4 bytes each -----------------//
int enc_ppr_addr[num_of_motors] = {
  0,
  4,
};

int cf_addr[num_of_motors] = {
  8,
  12,
};

int kp_addr[num_of_motors] = {
  16,
  20,
};

int ki_addr[num_of_motors] = {
  24,
  28,
};

int kd_addr[num_of_motors] = {
  32,
  36,
};

int rdir_addr[num_of_motors] = {
  40,
  44,
};

int maxVel_addr[num_of_motors] = {
  48,
  52,
};

int i2c_addr = 56;

int firstLoad_addr = 60;


float EEPROM_get(int eeprom_addr){
  float val;
  EEPROM.get(eeprom_addr, val);
  return val;
}


void resetParamsInStorage(){
  for (int i=0; i<num_of_motors; i+=1){
    EEPROM.put(enc_ppr_addr[i], 1000.0);
    EEPROM.put(cf_addr[i], 2.5);
    EEPROM.put(kp_addr[i], 0.0);
    EEPROM.put(ki_addr[i], 0.0);
    EEPROM.put(kd_addr[i], 0.0);
    EEPROM.put(rdir_addr[i], 1.0);
    EEPROM.put(maxVel_addr[i], 10.0);
  }
  EEPROM.put(i2c_addr, 85.0);

}

void initParams(){
  //check for firstLoad
  firstLoad = EEPROM_get(firstLoad_addr);
  if((int)firstLoad == 11){
    resetParamsInStorage();
    firstLoad = 0.0;
    EEPROM.put(firstLoad_addr, firstLoad);
  }

}

void loadStoredParams(){
  initParams();
  // load each parameter form the storage to the local variables

  for (int i=0; i<num_of_motors; i+=1){
    enc_ppr[i] = EEPROM_get(enc_ppr_addr[i]);
    cutOffFreq[i] = EEPROM_get(cf_addr[i]);
    kp[i] = EEPROM_get(kp_addr[i]);
    ki[i] = EEPROM_get(ki_addr[i]);
    kd[i] = EEPROM_get(kd_addr[i]);
    rdir[i] = (int)EEPROM_get(rdir_addr[i]);
    maxVel[i] = EEPROM_get(maxVel_addr[i]);
  }
  i2cAddress = (int)EEPROM_get(i2c_addr);
}
//-------------------------------------------------//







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





//--------------- serial communication functions ----------------//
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

  motor_is_commanded = true;
  // cmdVelTimeout = millis();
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
  motor_is_commanded = true;
  // cmdVelTimeout = millis();
  return 1.0;
}

void readPos(float &pos0, float &pos1)
{  
  float posData[num_of_motors];
  for (int i = 0; i < num_of_motors; i += 1){
    posData[i] = rdir[i] * position[i];
  }
  pos0 = posData[0];
  pos1 = posData[1];
}

void readFilteredVel(float &v0, float &v1)
{
  float velData[num_of_motors];
  for (int i = 0; i < num_of_motors; i += 1){
    velData[i] = (float)rdir[i] * filteredVel[i];
  }
  v0 = velData[0];
  v1 = velData[1];
}

void readUnfilteredVel(float &v0, float &v1)
{
  float velData[num_of_motors];
  for (int i = 0; i < num_of_motors; i += 1){
    velData[i] = (float)rdir[i] * unfilteredVel[i];
  }
  v0 = velData[0];
  v1 = velData[1];
}

void readTargetVel(float &v0, float &v1)
{
  float velData[num_of_motors];
  for (int i = 0; i < num_of_motors; i += 1){
    velData[i] = (float)rdir[i] * target[i];
  }
  v0 = velData[0];
  v1 = velData[1];
}

float setEncoderPPR(int motor_no, float ppr)
{
  if (motor_no<0 || motor_no>num_of_motors-1)
    return 0.0;

  enc_ppr[motor_no] = ppr;
  EEPROM.put(enc_ppr_addr[motor_no], enc_ppr[motor_no]);
  enc[motor_no].setPulsePerRev(enc_ppr[motor_no]);
  return 1.0;
}
float getEncoderPPR(int motor_no)
{
  if (motor_no<0 || motor_no>num_of_motors-1)
    return 1000.0;

  return enc_ppr[motor_no];
}


float setMotorKp(int motor_no, float Kp)
{
  if (motor_no<0 || motor_no>num_of_motors-1)
    return 0.0;

  kp[motor_no] = Kp;
  EEPROM.put(kp_addr[motor_no], kp[motor_no]);
  pidMotor[motor_no].setKp(kp[motor_no]);
  pidMotor[motor_no].begin();
  return 1.0;
}
float getMotorKp(int motor_no)
{
  if (motor_no<0 || motor_no>num_of_motors-1)
    return 0.0;

  return kp[motor_no];
}


float setMotorKi(int motor_no, float Ki)
{
  if (motor_no<0 || motor_no>num_of_motors-1)
    return 0.0;

  ki[motor_no] = Ki;
  EEPROM.put(ki_addr[motor_no], ki[motor_no]);
  pidMotor[motor_no].setKi(ki[motor_no]);
  pidMotor[motor_no].begin();
  return 1.0;
}
float getMotorKi(int motor_no)
{
  if (motor_no<0 || motor_no>num_of_motors-1)
    return 0.0;

  return ki[motor_no];
}


float setMotorKd(int motor_no, float Kd)
{
  if (motor_no<0 || motor_no>num_of_motors-1)
    return 0.0;

  kd[motor_no] = Kd;
  EEPROM.put(kd_addr[motor_no], kd[motor_no]);
  pidMotor[motor_no].setKd(kd[motor_no]);
  pidMotor[motor_no].begin();
  return 1.0;
}
float getMotorKd(int motor_no)
{
  if (motor_no<0 || motor_no>num_of_motors-1)
    return 0.0;

  return kd[motor_no];
}


float setRdir(int motor_no, float dir)
{
  if (motor_no<0 || motor_no>num_of_motors-1)
    return 0.0;

  if (dir >= 0)
    rdir[motor_no] = 1;
  else
    rdir[motor_no] = -1;

  EEPROM.put(rdir_addr[motor_no], (float)rdir[motor_no]);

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
  EEPROM.put(cf_addr[motor_no], cutOffFreq[motor_no]);
  velFilter[motor_no].setCutOffFreq(cutOffFreq[motor_no]);
  return 1.0;
}
float getCutoffFreq(int motor_no)
{
  if (motor_no<0 || motor_no>num_of_motors-1)
    return 2.5;

  return cutOffFreq[motor_no];
}



float setMaxVel(int motor_no, float max_vel)
{
  if (motor_no<0 || motor_no>num_of_motors-1)
    return 0.0;

  maxVel[motor_no] = fabs(max_vel);
  EEPROM.put(maxVel_addr[motor_no], maxVel[motor_no]);
  return 1.0;
}
float getMaxVel(int motor_no)
{
  if (motor_no<0 || motor_no>num_of_motors-1)
    return 10.0;

  return maxVel[motor_no];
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
  EEPROM.put(firstLoad_addr, 11.0);

  // reload to reset
  // loadStoredParams();
  // clearDataBuffer();

  return 1.0;
}


float getNumOfMotors()
{
  return (float)num_of_motors;
}

#include "i2c_comm.h"
float setI2cAddress(int address)
{
  if((address <= 0) || (address > 255)){
    return 0.0;
  }
  else {
    i2cAddress = address;
    EEPROM.put(i2c_addr, (float)i2cAddress);

    Wire.begin(i2cAddress);

    return 1.0;
  }
}
float getI2cAddress()
{
  return (float)i2cAddress;
}
//-------------------------------------------------------------------//



#endif