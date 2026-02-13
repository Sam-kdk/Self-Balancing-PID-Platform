#include <Servo.h>

Servo servo;

// ---------------- PINS ----------------
#define trigPin 2
#define echoPin 3
#define servoPin 5

// ---------------- PID CONSTANTS ----------------
double kp = 15.0;   // Proportional gain
double ki = 0.01;   // Integral gain
double kd = 10.0;   // Derivative gain

// ---------------- PLATFORM ----------------
double setPoint = 12.5;          // Desired ball distance in cm
double platformLength = 28.0;    // Pendulum length

// ---------------- PID VARIABLES ----------------
double error = 0;
double lastError = 0;
double integral = 0;
unsigned long lastTime = 0;

// ---------------- SERVO SETTINGS ----------------
int servoCenter = 90;    // Neutral angle (pendulum vertical)
int servoMin = 45;       // Max backward tilt
int servoMax = 135;      // Max forward tilt
int currentServo = servoCenter;
int servoStep = 3;       // Step for smooth motion

// ---------------- SETUP ----------------
void setup() {
  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);

  servo.attach(servoPin);
  servo.write(servoCenter);  // Start vertical

  Serial.begin(9600);
  lastTime = millis();
}

// ---------------- LOOP ----------------
void loop() {
  // Measure ball distance
  double distance = getSmoothedDistance();
  if(distance == -1) return;

  // PID computation
  unsigned long now = millis();
  double dt = (now - lastTime) / 1000.0;
  lastTime = now;
  if(dt <= 0) return;

  error = setPoint - distance;

  // Integral with anti-windup
  integral += error * dt;
  integral = constrain(integral, -30, 30);

  // Derivative
  double derivative = (error - lastError) / dt;
  lastError = error;

  // PID output
  double output = (kp * error) + (ki * integral) + (kd * derivative);

  // Compute target servo angle
  int targetServo = servoCenter + output;
  targetServo = constrain(targetServo, servoMin, servoMax);

  // Smooth servo motion
  if(abs(targetServo - currentServo) > 1){
    if(targetServo > currentServo) currentServo += servoStep;
    else currentServo -= servoStep;
    currentServo = constrain(currentServo, servoMin, servoMax);
    servo.write(currentServo);
  }

  // Debug output
  Serial.print("Ball Dist: ");
  Serial.print(distance);
  Serial.print(" cm, Servo Angle: ");
  Serial.println(currentServo);

  delay(5);  // Fast loop for smooth response
}

// ---------------- SMOOTHED DISTANCE ----------------
double getSmoothedDistance(){
  const int samples = 10;  // Moving average for TT ball
  double sum = 0;
  int validCount = 0;
  
  for(int i=0;i<samples;i++){
    double d = getDistance();
    if(d != -1){
      sum += d;
      validCount++;
    }
    delay(2);
  }

  if(validCount == 0) return -1;
  return sum / validCount;
}

// ---------------- RAW DISTANCE ----------------
double getDistance(){
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  long duration = pulseIn(echoPin, HIGH, 30000); // 30ms timeout
  if(duration == 0) return -1;

  double distance = duration * 0.0343 / 2.0; // Convert to cm
  distance = constrain(distance, 0, platformLength);
  return distance;
}
