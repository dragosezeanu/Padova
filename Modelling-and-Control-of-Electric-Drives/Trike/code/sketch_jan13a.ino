// L2930 needs to be powered in both Power terminals, to not have floating voltage
 //no libraries have to be downloaded
#include <pwm.h>
#include <Arduino_FreeRTOS.h>

// WARNING: On a real Arduino Uno, attachInterrupt() only works on pins 2 and 3.
// We are using encA2 = 12 with attachInterrupt(digitalPinToInterrupt(encA2), ...) — that would not work on real hardware.

// --- Motor 1 pins ---

//
const int IN1 = 11;  // 1A
const int IN2 = 10;  // 2A

// --- Motor 2 pins ---

const int IN3 = 6;
const int IN4 = 5;

// --- Motor 1 Encoders ---

//this model is a quadrature/rotary encoder which determines
//direction of rotation based on which channel waveform leads the other

const byte encA = 1;  // Channel A (interrupt)
const byte encB = 2;  // Channel B

// --- Motor 2 Encoders ---

const byte encA2 = 4;
const byte encB2 = 3;

volatile long encoderCount = 0;   // Motor 1 encoder count (volatile for GPIO datalogging)
volatile long encoderCount2 = 0;  // Motor 2 encoder count

// --- Control parameters ---
const float Ts = 0.05;  // 50 ms control period
const unsigned long Ts_ms = 50;
const float TICKS_PER_REV = 960.0;  // <-- set this to the encoder's CPR/PPR


// desired speeds in rpm (sign convention: negative = forward as in your logs)
float wref1 = 0;  //right
float wref2 = 0;  //left

// PI gains (to be tuned)
float Kp1 = 0.005;
float Ki1 = 0.05;
float Kp2 = 0.005;
float Ki2 = 0.05;

// controller state
float u1 = 0.0;  // control output for motor 1 in [-1,1]
float u2 = 0.0;  // control output for motor 2 in [-1,1]
float integ1 = 0.0;
float integ2 = 0.0;

// last encoder counts for speed calculation
long lastEnc1 = 0;
long lastEnc2 = 0;

float dist_right = 0;
float dist_left = 0;

unsigned long lastControlTime = 0;
const float diameter = 0.065;

int trigPin = 8;
int echoPin = 7;
const int servoPin = 9;
PwmOut servo(servoPin);
float rpm2speed(float rpm) {
  return rpm * 3.141 * diameter / 60;
}
/*
@return rpm form speed in m/s
*/
float speed2rpm(float speed) {
  return speed * 60 / (3.141 * diameter);
}
int timerturn;

void TurnRight() {
  wref1 = speed2rpm(0.025);
  wref2 = speed2rpm(-0.025);
  timerturn = millis();
}

void TurnLeft() {
  wref1 = speed2rpm(-0.025);
  wref2 = speed2rpm(+0.025);
  timerturn = millis();
}

void TurnAround() {
  wref1 = speed2rpm(0.05);
  wref2 = speed2rpm(-0.05);
  timerturn = millis();
}
float sonic() {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);
  int duration = pulseIn(echoPin, HIGH);
  float distance = (duration * .0343) / 2;  //in cm
  return distance;
}

void setup() {
  servo.begin(50.0, (float)1 / 20);
  Serial.begin(115200);
  Serial.print("booting");

  //arduino outputs as H-bridge inputs

  
  //Motor 1:

  pinMode(encA, INPUT_PULLUP);
  pinMode(encB, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(encB), encoderISR, FALLING);

  //Motor 2:


  pinMode(encA2, INPUT_PULLUP);
  pinMode(encB2, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(encB2), encoderISR2, FALLING);

  // start stopped***
  setMotor1(0.0);
  setMotor2(0.0);

  noInterrupts();
  encoderCount = 0;
  encoderCount2 = 0;
  lastEnc1 = 0;
  lastEnc2 = 0;
  interrupts();

  lastControlTime = millis();


  servo.pulseWidth_us(1300);  //400 to 2200
  delay(1);
  xTaskCreate(MotorControlTask, "CTRL", 256, NULL, 3, NULL);
  xTaskCreate(HighLevelBehaviour, "CTRL", 256, NULL, 3, NULL);



  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT_PULLDOWN);


  vTaskStartScheduler();
}

float setdist = 20;
volatile float distance_cm;

void HighLevelBehaviour(void *pvParameters) {
  int turntimer_wait_time_ms = 4500;  // we turn for 4.5s
  while (true) {

    if (timerturn) {
      if (millis() - timerturn > turntimer_wait_time_ms) {
        wref1 = 0;
        wref2 = 0;
        timerturn = 0;
      }
    } else {

      distance_cm = sonic();

      if (distance_cm > 40) {
        wref1 = speed2rpm(0.10);
        wref2 = speed2rpm(0.10);
      }

      if (distance_cm < 40 && distance_cm > setdist) {
        wref1 = speed2rpm(0.05);
        wref2 = speed2rpm(0.05);
      }

      if (distance_cm < setdist) {
        stop();
        servo.pulseWidth_us(400);
        vTaskDelay(500);
        dist_left = sonic();
        servo.pulseWidth_us(2200);
        vTaskDelay(500);
        dist_right = sonic();
        if (dist_right > setdist && dist_left > setdist) {
          if (dist_right >= dist_left) {
            TurnRight();
          } else {
            TurnLeft();
          }
        } else {
          TurnAround();
        }


        servo.pulseWidth_us(1300);
      }
    }
    vTaskDelay(50);
  }
}
void MotorControlTask(void *pvParameters) {
  // simple anti-windup limit on integral
  const float INTEG_LIMIT = 100;  // or ~1.0 / Ki1
  while (true) {

    // --- Read encoder counts atomically ---

    //To read encoder counts atomically, you must use a mechanism to prevent a race
    //condition where the count is updated between the time the read operation begins
    //and ends. Here we do that using noInterrupts()~interrupts() delimiting

    noInterrupts();
    long enc1 = encoderCount;
    long enc2 = encoderCount2;
    interrupts();

    long delta1 = enc1 - lastEnc1;
    long delta2 = enc2 - lastEnc2;
    lastEnc1 = enc1;
    lastEnc2 = enc2;

    // ticks per second
    float ticksPerSec1 = delta1 / Ts;
    float ticksPerSec2 = delta2 / Ts;

    // convert to rpm
    float w1 = (ticksPerSec1 / TICKS_PER_REV) * 60;
    float w2 = (ticksPerSec2 / TICKS_PER_REV) * 60;

    // --- PI control for Motor 1 ---
    // now wref1 is in rpm, w1 is in rpm
    float e1 = wref1 - w1;
    integ1 += e1 * Ts;



    if (integ1 > INTEG_LIMIT) integ1 = INTEG_LIMIT;
    if (integ1 < -INTEG_LIMIT) integ1 = -INTEG_LIMIT;

    u1 = Kp1 * e1 + Ki1 * integ1;

    // --- PI control for Motor 2 ---
    float e2 = wref2 - w2;
    integ2 += e2 * Ts;


    if (integ2 > INTEG_LIMIT) integ2 = INTEG_LIMIT;
    if (integ2 < -INTEG_LIMIT) integ2 = -INTEG_LIMIT;

    u2 = Kp2 * e2 + Ki2 * integ2;


    // saturate control to [-1,1]
    if (u1 > 1.0) u1 = 1.0;
    if (u1 < -1.0) u1 = -1.0;
    if (u2 > 1.0) u2 = 1.0;
    if (u2 < -1.0) u2 = -1.0;

    // apply control to motors


    setMotor1(u1);
    setMotor2(u2);

    // --- logging ---
    if (false) {

      Serial.print("w1:");
      Serial.print(rpm2speed(w1));
      Serial.print(",");
      Serial.print("integ1:");
      Serial.print(integ1);
      Serial.print(",");
      Serial.print("e1:");
      Serial.print(e1);
      Serial.print(",");
      Serial.print("wref1:");
      Serial.print(rpm2speed(wref1));
      Serial.print(",");
      Serial.print(" wref2:");
      Serial.print(rpm2speed(wref2));
      Serial.print(",");
      Serial.print("  w2:");
      Serial.print(rpm2speed(w2));
      Serial.print(",");
      Serial.print("u1:");
      Serial.print(u1, 2);
      Serial.print(",");
      Serial.print("u2:");
      Serial.println(u2, 2);
      Serial.print(",");
      Serial.print("dist_cm:");
      Serial.println(distance_cm, 2);
    }
    vTaskDelay(Ts_ms);
  }
}

void loop() {
}

// nothing else in main loop; everything is time-driven by Ts


// value in [-1, 1] for Motor 1
void setMotor1(float value) {
  int pwm = (int)(fabs(value) * 255.0);
  pwm = constrain(pwm, 0, 255);

  if (value > 0) {  // forward
    analogWrite(IN1, pwm);
    digitalWrite(IN2, LOW);
  } else {  // reverse
    analogWrite(IN2, pwm);
    digitalWrite(IN1, LOW);
  }  
}

// value in [-1, 1] for Motor 2
void setMotor2(float value) {
  int pwm = (int)(fabs(value) * 255.0);
  pwm = constrain(pwm, 0, 255);


  if (value > 0) {  // forward
    analogWrite(IN3, pwm);
    digitalWrite(IN4, LOW);
  } else {  // reverse
    analogWrite(IN4, pwm);
    digitalWrite(IN3, LOW);
  }

  // analogWrite(EN3_4, pwm);
}

void stop() {
  wref1 = 0;
  wref2 = 0;
  //integ1=0; //this does not help at all. Sometimes the wheel turns fast.
  //integ2=0;
  setMotor1(0);  //stoppingn instantly
  setMotor2(0);
}


void encoderISR() {
  // check B to know direction
  if (digitalRead(encA)) encoderCount++;
  else encoderCount--;
}

void encoderISR2() {
  // check B to know direction
  if (digitalRead(encA2)) encoderCount2++;
  else encoderCount2--;
}
