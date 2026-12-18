#include <Arduino.h>
#include "command_functions.h"
#include "serial_comm.h"



/*-------------- CUSTOM DELAY FUNCTION ----------------*/
void delayMs(int ms) {
  for (int i = 0; i < ms; i += 1) {
    delayMicroseconds(1000);
  }
}
/*------------------------------------------------------*/


/*-------------- ENCODER SETUP ----------------*/
void readEncoder0() {
  unsigned long t = micros();
  enc[0].freqPerTick = 1000000.00 / (float)(t - enc[0].oldFreqTime);
  enc[0].oldFreqTime = t;
  enc[0].checkFreqTime = t;

  if (digitalRead(enc[0].dirPin) == 1) {
    enc[0].tickCount += 1;
    enc[0].frequency = enc[0].freqPerTick / (float)enc[0].pulsePerRev;
  } else {
    enc[0].tickCount -= 1;
    enc[0].frequency = -1.00 * enc[0].freqPerTick / (float)enc[0].pulsePerRev;
  }

}

void readEncoder1() {
  unsigned long t = micros();
  enc[1].freqPerTick = 1000000.00 / (float)(t - enc[1].oldFreqTime);
  enc[1].oldFreqTime = t;
  enc[1].checkFreqTime = t;

  if (digitalRead(enc[1].dirPin) == 1) {
    enc[1].tickCount += 1;
    enc[1].frequency = enc[1].freqPerTick / (float)enc[1].pulsePerRev;
  } else {
    enc[1].tickCount -= 1;
    enc[1].frequency = -1.00 * enc[1].freqPerTick / (float)enc[1].pulsePerRev;
  }

}


void encoderInit() {
  enc[0].setPulsePerRev(enc_ppr[0]);
  enc[1].setPulsePerRev(enc_ppr[1]);

  enc[0].setStopFreqInUs(enc_stopFreq[0]);
  enc[1].setStopFreqInUs(enc_stopFreq[1]);
  
  attachInterrupt(digitalPinToInterrupt(enc[0].clkPin), readEncoder0, FALLING);
  attachInterrupt(digitalPinToInterrupt(enc[1].clkPin), readEncoder1, FALLING);
}
/*--------------------------------------------*/


/*-------------- VELOCITY FILTER SETUP ----------------*/
void velFilterInit()
{
  for (int i = 0; i < num_of_motors; i += 1)
  {
    velFilter[i].setOrder(filterOrder);
    velFilter[i].setCutOffFreq(cutOffFreq[i]);
  }
}
/*-----------------------------------------------------*/


/*-------------- PID CONTROL SETUP ----------------*/
void pidInit()
{
  for (int i = 0; i < num_of_motors; i += 1)
  {
    pidMotor[i].setParameters(kp[i], ki[i], kd[i], outMin, outMax);
    pidMotor[i].begin();
  }
}
/*--------------------------------------------------*/




unsigned long serialCommTime, serialCommTimeInterval = 8; //ms -> (1000/sampleTime) hz

void setup() {

  /* ----- MAKE ALL PWM PINS OPERATE AT 976.56HZ (same as Timer0 Default) --------- */

  // Timer 0 (Pin 6): Leave untouched -> 976.56 Hz Fast PWM (millis/delay stay normal)

  // Timer 1 (Pins 9 & 10): Set to 8-bit Fast PWM, Prescaler 64 -> 976.56 Hz
  TCCR1A = (TCCR1A & 0b11111100) | 0x01; // WGM10 = 1 (8-bit Fast PWM part 1)
  TCCR1B = (TCCR1B & 0b11100000) | 0x0B; // WGM12 = 1 (part 2) + CS11:10 = 011 (Prescaler 64)

  // Timer 2 (Pin 11): Set to 8-bit Fast PWM, Prescaler 64 -> 976.56 Hz
  TCCR2A = (TCCR2A & 0b11111100) | 0x03; // WGM21:20 = 11 (8-bit Fast PWM)
  TCCR2B = (TCCR2B & 0b11111000) | 0x04; // CS22 = 1 (Prescaler 64)

  /*---------------------------------------------------------------------------------*/

  loadStoredParams();

  Serial.begin(115200);
  Serial.setTimeout(2);

  Wire.begin(i2cAddress);
  // Disable internal pull-ups on SDA (A4) and SCL (A5)
  // Since external 10k or 4.7k ohms resistor is being used
  digitalWrite(SDA, LOW);
  digitalWrite(SCL, LOW);
  Wire.onReceive(onReceive);
  Wire.onRequest(onRequest);
  
  encoderInit();
  velFilterInit();
  pidInit();

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
  delay(750);
  digitalWrite(LED_PIN, HIGH);
  delay(750);
  digitalWrite(LED_PIN, LOW);
  
  serialCommTime = millis();
}


void loop() {

  unsigned long now = millis();

  /*--useful for velocity reading to check when rotation has stopped--*/
  ///// do not touch ////////
  enc[0].resetFrequency();
  enc[1].resetFrequency();
  /*----------------------------*/

  position[0] = enc[0].getAngPos();
  position[1] = enc[1].getAngPos();

  unfilteredVel[0] = enc[0].getAngVel();
  unfilteredVel[1] = enc[1].getAngVel();

  filteredVel[0] = velFilter[0].filt(unfilteredVel[0]);
  filteredVel[1] = velFilter[1].filt(unfilteredVel[1]);

  if (pidMode)
  {
    for (int i = 0; i < num_of_motors; i += 1)
    {
      output[i] = pidMotor[i].compute(target[i], filteredVel[i]);
      motor[i].sendPWM((int)output[i]);
    }
  }

  // stop motor if target is zero.
  if (abs(target[0]) < 0.1 && abs(target[1]) < 0.1)
  {
    if (pidMode == 1)
    {
        for (int i = 0; i < num_of_motors; i += 1)
        {
          target[i] = 0.0;
          pidMotor[i].reset();
        }
        setPidModeFunc(0);
    }
  }
  else
  {
    if (pidMode == 0)
    {
      setPidModeFunc(1);
    }
  }


  if (motor_is_commanded) {
    cmdVelTimeout = now;
    motor_is_commanded = false;
  }


  if (cmdVelTimeoutInterval > 0)
  {
    if ((now - cmdVelTimeout) >= cmdVelTimeoutInterval)
    {
      if (pidMode == 1) writeSpeed(0.0, 0.0);
      else writePWM(0, 0);
    }
  }


  if ((now - serialCommTime) >= serialCommTimeInterval) {
    recieve_and_send_data();
    serialCommTime = now;
  }

}