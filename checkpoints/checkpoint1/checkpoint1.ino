#include <MeMCore.h>

MeDCMotor leftMotor(M1);
MeDCMotor rightMotor(M2);
MeLineFollower lineFinder(PORT_1);
MeUltrasonicSensor ultraSensor(PORT_2); 
MeBuzzer buzzer;
const int SPEED = 150;
int turningTime = 565;
int forwardTime = 1150;
int nudge=20;
int delayTime=500;
int leftSpeed=165;
int rightSpeed=150;


void setup() {
  delay(7000);
  Serial.begin(9600); 
}

void celebrate() {
// Each of the following "function calls" plays a single tone.
// The numbers in the bracket specify the frequency and the duration (ms)
  buzzer.tone(392, 200);
  buzzer.tone(523, 200);
  buzzer.tone(659, 200);
  buzzer.tone(784, 200);
  buzzer.tone(659, 150);
  buzzer.tone(784, 400);
  buzzer.noTone();
}
void stopMotors() {
  leftMotor.stop();
  rightMotor.stop();
}
void moveForward() {
  // Code for moving forward for some short interval}
  leftMotor.run(-leftSpeed);
  rightMotor.run(rightSpeed);
}
void turnRight() {// Code for turning right 90 deg}leftMotor.run(SPEED);
  rightMotor.run(-SPEED);
  leftMotor.run(-SPEED);
  delay(turningTime);
  stopMotors();
  delay(delayTime);
}
void turnLeft() {// Code for turning left 90 deg}
  leftMotor.run(SPEED);
  rightMotor.run(SPEED);
  delay(turningTime);
  stopMotors();
  delay(delayTime);
  }
void uTurn() {// Code for u-turn
  rightMotor.run(-SPEED);
  leftMotor.run(-SPEED);
  delay(2*turningTime);
  stopMotors();
  delay(delayTime);

  }
void doubleLeftTurn() {// Code for double left turn}leftMotor.run(SPEED);
  
  turnLeft();
  
  stopMotors();
  delay(delayTime);

  moveForward();
  delay(forwardTime);

  stopMotors();
  delay(delayTime);

  turnLeft();
  delay(delayTime);
  }
void doubleRightTurn() {// Code for double right turn}leftMotor.run(-SPEED);
  turnRight();
  
  stopMotors();
  delay(delayTime);

  moveForward();
  delay(forwardTime);

  stopMotors();
  delay(delayTime);

  turnRight();
  delay(delayTime);
  }
void nudgeLeft() {// Code for nudging slightly to the left for some short interval
  leftMotor.run(leftSpeed);
  rightMotor.run(rightSpeed);
  delay(nudge);
}
void nudgeRight() {// Code for nudging slightly to the right for some short interval
  leftMotor.run(-leftSpeed);
  rightMotor.run(-rightSpeed);
  delay(nudge);
}
void shineIR() {// Code for turning on the IR emitter only
}
void shineRed() {// Code for turning on the red LED only
}
void shineGreen() {// Code for turning on the green LED only
}
void shineBlue() {// Code for turning on the blue LED only
}
int detectColour()
{
// Shine Red, read LDR after some delay
// Shine Green, read LDR after some delay
// Shine Blue, read LDR after some delay
// Run algorithm for colour decoding
}

void loop()
{
// Read ultrasonic sensing distance (choose an appropriate timeout)
// Read IR sensing distance (turn off IR, read IR detector, turn on IR, read IR detector, estimate distance)
// if within black line, stop motor, detect colour, and take corresponding action
// else if too near to left wall, nudge right
// else if too near to right wall, nudge left
// else move forward

  int sensorState = lineFinder. readSensors();
  
  if(sensorState==S1_IN_S2_IN)
  {
      Serial.println("Sensor 1 and 2 are inside of black line");
      stopMotors();
      delay(1000);
      uTurn();
  }
  // Read the distance directly in centimeters from the specified port
  long distanceCm = ultraSensor.distanceCm();
  
  // Print the results to the Serial Monitor
  moveForward();
  delay(10);
  Serial.print("Distance: ");
  Serial.print(distanceCm);
  Serial.println(" cm");
  if(distanceCm<=6){
    nudgeLeft();
    }
  if(distanceCm<=25&&distanceCm>=14){
    nudgeRight();
    }

  
  // Wait 100 milliseconds before taking the next reading
  
   
}