#include "api/Common.h"
#include <api/Interrupts.h>
#include <SparkFun_TB6612.h>
#include <Arduino.h>
#include <PID_v1.h>
#include <RotaryEncoder.h>

struct WheelTuning {
    double kP = 0.0;
    double kI = 0.0;
    double kD = 0.0;
};

struct PIDInOut {
    double Input;
    double Output;
    double Setpoint;
};

// Motor Driver Pins
#define AIN1 2
#define BIN1 7
#define AIN2 4
#define BIN2 8
#define PWMA 5
#define PWMB 6
#define STBY 9

// Arduino Pins
#define AENC1 2
#define AENC2 3
#define BENC1 4
#define BENC2 5

const double TICKS_PER_REV = 60;

const double WHEEL_CIRCUMFERENCE_M = 0.047625 * PI;
const double METERS_PER_TICK = WHEEL_CIRCUMFERENCE_M / TICKS_PER_REV;

Motor leftMotor(AIN1, AIN2, PWMA, 1, STBY);
Motor rightMotor(BIN1, BIN2, PWMB, -1, STBY);

RotaryEncoder *leftEncoder = new RotaryEncoder(AENC1, AENC2, RotaryEncoder::LatchMode::TWO03);
RotaryEncoder *rightEncoder = new RotaryEncoder(BENC1, BENC2, RotaryEncoder::LatchMode::TWO03);

WheelTuning leftTuningVel{0.0, 0.0, 0.0};
WheelTuning rightTuningVel{0.0, 0.0, 0.0};

WheelTuning leftTuningDist{0.0, 0.0, 0.0};
WheelTuning rightTuningDist{0.0, 0.0, 0.0};

PIDInOut leftInOutVel;
PIDInOut rightInOutVel;

PIDInOut leftInOutDist;
PIDInOut rightInOutDist;

PID leftPIDVel(&leftInOutVel.Input, &leftInOutVel.Output, &leftInOutVel.Setpoint, leftTuningVel.kP, leftTuningVel.kI, leftTuningVel.kD, DIRECT);
PID rightPIDVel(&rightInOutVel.Input, &rightInOutVel.Output, &rightInOutVel.Setpoint, rightTuningVel.kP, rightTuningVel.kI, rightTuningVel.kD, DIRECT);

PID leftPIDDist(&leftInOutDist.Input, &leftInOutDist.Output, &leftInOutDist.Setpoint, leftTuningDist.kP, leftTuningDist.kI, leftTuningDist.kD, DIRECT);
PID rightPIDDist(&rightInOutDist.Input, &rightInOutDist.Output, &rightInOutDist.Setpoint, rightTuningDist.kP, rightTuningDist.kI, rightTuningDist.kD, DIRECT);

void leftTick() {
    leftEncoder->tick();
}

void rightTick() {
    rightEncoder->tick();
}

void driveDistance(double targetMeters) {
    leftInOutDist.Setpoint = targetMeters;
    rightInOutDist.Setpoint = targetMeters;

    leftEncoder->setPosition(0); // reset the encoder's internal counter
    rightEncoder->setPosition(0); // reset the encoder's internal counter

    //the rest of the code is gonna go here soon

    unsigned long prevTime = millis(); // everything going to break if this isn't here
    int settledCount = 0; // still don't know what that does

    while(true){
        unsigned long now = millis();
        double dt = (now - prevTime) / 1000.0;

        // lopp gotta run at 100hz which is 10 ms for everything mathwise to function
        if (dt < 0.01) continue;
        prevTime = now;

        // DIST PID

        // read encoders and find current distance
        long ticksL = leftEncoder->getPosition();
        long ticksR = rightEncoder->getPosition();

        double distL = ticksL * METERS_PER_TICK;
        double distR = ticksR * METERS_PER_TICK;
        double avgDist = (distL + distR) / 2.0; // average distance

        double distErr = targetMeters - avgDist;

        // outer pid which is distance -> target velocity

        leftInOutDist.Input = distL;
        rightInOutDist.Input = distR;

        leftPIDDist.Compute();
        rightPIDDist.Compute();

        // VELOCITY PID

        long velLeft = leftEncoder->getRPM() * WHEEL_CIRCUMFERENCE_M;
        long velRight = rightEncoder->getRPM() * WHEEL_CIRCUMFERENCE_M;

        leftInOutVel.Input = velLeft;
        rightInOutVel.Input = velRight;

        leftInOutVel.Setpoint = leftInOutDist.Output;
        rightInOutVel.Setpoint = rightInOutDist.Output;

        leftPIDVel.Compute();
        rightPIDVel.Compute();

        // TODO: NEED TO CHANGE BEFORE TESTING SINCE DRIVE IS PWM DUTY WHICH NEEDS TO BE MAPPED TO VELOCITY!!
        leftMotor.drive(leftInOutVel.Output);
        rightMotor.drive(rightInOutVel.Output);

        // G. Exit when settled within 5 mm for 200 ms (20 loops)
        if (fabs(distErr) < 0.005 && fabs(velLeft) < 0.02) {
            settledCount++;
            if (settledCount >= 20) break;
        } else {
            settledCount = 0;
        }
    }

    leftMotor.brake();
    rightMotor.brake();
}

void setup() {
    Serial.begin(115200);

    leftPIDDist.SetMode(AUTOMATIC);
    rightPIDDist.SetMode(AUTOMATIC);

    leftPIDVel.SetMode(AUTOMATIC);
    rightPIDVel.SetMode(AUTOMATIC);

    attachInterrupt(digitalPinToInterrupt(AENC1), leftTick, CHANGE);
    attachInterrupt(digitalPinToInterrupt(AENC2), leftTick, CHANGE);

    attachInterrupt(digitalPinToInterrupt(BENC1), rightTick, CHANGE);
    attachInterrupt(digitalPinToInterrupt(BENC2), rightTick, CHANGE);
}

void loop() {

}
