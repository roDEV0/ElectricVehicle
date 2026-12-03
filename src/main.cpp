#include <Arduino.h>
#include <Wire.h>
#include <SparkFun_BNO08x_Arduino_Library.h>
#include <TB6612FNG.h>
#include <ESP32Encoder.h>
<<<<<<< HEAD



int myFunction(int, int);
=======
>>>>>>> e670817 (Configure the ESP32 Arduino environment and add dependencies for the)

const int PWMA = 2, AIN1 = 3, AIN2, 4;
const int PWMB = 8, BIN1 = 9, BIN2 = 10;
const int STBY = 5;

const int ENC_LEFT_A = 6, ENC_LEFT_B = 7;
const int ENC_RIGHT_A = 11, ENC_RIGHT_B = 12;

// assuming a 5:1 gear ratio on the polulu motor
// 5:1 gear ratio * 12 CPR encoder = 60 ticks per wheel revolution
const double TICKS_PER_REV = 60;

int speedCapMinimum = -1.5;
int speedCapMaximum = 1.5;


// the wheels 1-7/8" wheel = 1.875 inches = 0.047625 meters ( diamater)
const double WHEEL_CIRCUMFERENCE_M = 0.047625 * PI;
const double METERS_PER_TICK = WHEEL_CIRCUMFERENCE_M / TICKS_PER_REV;

// the things
//
// stby should be how the TB6612FNG can turn on and off or whatever
// the 1 is the offset so if we mess up wiring, we can fix it 
// without having to change all the code
Motor motorLeft(AIN1, AIN2, PWMA, 1, STBY);
Motor motorRight(BIN1, BIN2, PWMB, 1, STBY);
ESP32Encoder encLeft;
ESP32Encoder encRight;

//ramdom numbers for outer loop distance (meters -> target velocity (meters/sec)) 
double kpDist = 2.0, kiDist = 0.0, kdDist = 0.1;
// random numbers for inner loop velocity (meters/sec -> motor PWM (-255 to 255))
double kpVel = 150.0, kiVel = 10, kdVel = 0.0;

void driveDistance(double targetMeters) {
  encLeft.clearCount(); // reset the encoder's internal counter
  encRight.clearCount(); // reset the encoder's internal counter
  
  //the rest of the code is gonna go here soon

  double prevDistanceError = 0, integralDistance = 0;
  double prevVelocityErrorLeft = 0, integralVelocityErrorLeft = 0;
  double prevVelocityErrorLRight = 0, integralVelocityErrorRight = 0;

  long prevTickL = 0, prevTicksR = 0;
  unsigned long prevTime = millis(); // everything going to break if this isn't here
  int settledCount = 0; // still don't know what that does

  while(true){
    unsigned long now = millis();
    remdouble dt = (now - prevTime) / 100.0 // time elapsed in seconds ( maybe? should be?)
    
    // lopp gotta run at 100hz which is 10 ms for everything mathwise to function
    (if dt< 0.01) continue;
      prevTime = now;

    // read encoders and find current distance
    long ticksL = encLeft.getCount();
    long ticksR = encRight.getCount();

    double distL = ticksL * METERS_PER_TICK;
    double distR = ticksR * METERS_PER_TICK;
    double avgDist = (distL + distR) / 2.0; // average distance
    
    // outer pid which is distance -> target velocity
    double distError = targetMeters - avgDis
    double leftDistError = targetMeters - distL;
    double rightDistError = targetMeters - distR;
    integralDistance += distError * dt;
    double derivDistance = (distError - prevDistanceError) / dt


    double targetVel = (kpDist * distError) + (kiDist * integralDistance) + (kdDist * derivDistance);
    // capping speed 
    targetVel = constrain(targetVel, speedCapMinimum, speedCapMaximum);
    // left to do is just calculate actual wheel velocity 
    // and inner pid for both wheels and send the power to the motor
  }
}

