#ifndef ENCODER_SETUP_H
#define ENCODER_SETUP_H

#include <Arduino.h>
#include <util/atomic.h>


class QuadEncoder {
public:
  int clkPin, dirPin;
  float pulsePerRev;
  volatile long tickCount;
  float freqPerTick, frequency;
  volatile unsigned long oldFreqTime, checkFreqTime;
  

  QuadEncoder(int clk_pin, int dir_pin, float ppr) {
    clkPin = clk_pin;
    dirPin = dir_pin;
    pulsePerRev = ppr;

    pinMode(clkPin, INPUT_PULLUP);
    pinMode(dirPin, INPUT_PULLUP);

    oldFreqTime = micros();
    checkFreqTime = micros();
  }

  void setPulsePerRev(float ppr){
    pulsePerRev = ppr;
  }

  float getAngPos() {
    long ticks;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE){
      ticks = tickCount;
    }
    return (2.00 * PI * (float)ticks) / pulsePerRev; 
  }

  float getAngVel() {
    float freq;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE){
      freq = frequency;
    }
    return 2.00 * PI * freq;
  }

  void setStopFreqInUs(unsigned long freq){
    freqSampleTime=freq;
  }
  
  void resetFrequency() {
    if (micros() - checkFreqTime >= freqSampleTime) {
      frequency = 0;
    }
  }

  void clearTickCounts()
  {
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE){
      tickCount=0;
    }
  }



private:
  unsigned long freqSampleTime=5000;
  
};


#endif