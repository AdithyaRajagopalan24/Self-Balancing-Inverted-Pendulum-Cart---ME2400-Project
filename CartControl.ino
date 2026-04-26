const int IN1 = 27;
const int IN2 = 26;
const int IN3 = 25;
const int IN4 = 33;
const int ENA = 14;
const int ENB = 32;
const int deadzone = 150;


// PID PARAMETERS INPUT THE PID VALUES HERE THIS IS ONLY PLACEHOLDER
const float Ts = 0.001;
float P = 0.5;
float I = 0.01;
float D = 0.01;
float N = 10.0; // Just check based on noise

float integrator = 0.0;
float derivative_state = 0.0;
float error = 0.0;
float prev_error = 0.0;
float control_output = 0.0;

// 1ms scheduler
unsigned long lastTime = 0;
const unsigned long Ts_us = 1000;

// Reaction wheel motor CHECK FREQ AND RESOLUTION
const int RW_PWM = 4;
const int RW_DIR = 16;
const int pwmChannel = 0;
const int pwmFreq = 20000;
const int pwmResolution = 8;



const int CH1 = 5;
const int CH2 = 18;

void setup() {
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(CH1, INPUT);
  pinMode(CH2, INPUT);

  digitalWrite(ENA,HIGH);
  digitalWrite(ENB,HIGH);
  Serial.begin(2000000);



  // Reaction wheel PWM setup
  // ledcSetup(pwmChannel, pwmFreq, pwmResolution);
  // ledcAttachPin(RW_PWM, pwmChannel);
  ledcAttach(RW_PWM, pwmFreq, pwmResolution);
  pinMode(RW_DIR, OUTPUT);

  // Start scheduler
  lastTime = micros();
}

void loop() {
  if (micros() - lastTime >= Ts_us) {
    lastTime += Ts_us;
    // Reaction wheel control
    runPID();
  }
  int ch1 = pulseIn(CH1, HIGH, 25000); // left-right
  int ch2 = pulseIn(CH2, HIGH, 25000); // forward-back

  // Safety check
  if (ch1 == 0 || ch2 == 0) return;

  int turn = ch1 - 1500;
  int throttle = ch2 - 1500;


  // Deadzone
  if (abs(turn) < deadzone) turn = 0;
  if (abs(throttle) < deadzone) throttle = 0;

  int leftMotor = throttle + turn;
  int rightMotor = throttle - turn;

  driveMotor(leftMotor, IN1, IN2);
  driveMotor(rightMotor, IN3, IN4);
  Serial.print(throttle);
  Serial.print("        ");
  Serial.println(turn);
}

void runPID() {
  // potentiometer
  float angle = readAngle();

  error = 0.0 - angle;
  // Filtered derivative
  float a = 1.0 / (1.0 + N * Ts);
  float b = N / (1.0 + N * Ts);

  derivative_state = a * derivative_state + b * (error - prev_error);

  // Anti-windup integrator
  float unsat = P * error + integrator + D * derivative_state;
  if (unsat < 255 && unsat > -255) {
      integrator += I * Ts * error;
  }
  control_output = P * error + integrator + D * derivative_state;

  // Saturation : CHECK OUTPUT SATURATION, I.E. MOTOR COMMAND RANGE
  if (control_output > 255) control_output = 255;
  if (control_output < -255) control_output = -255;
  driveReactionWheel((int)control_output);
  prev_error = error;
}

void driveReactionWheel(int speed) {
  if (speed >= 0) {
    digitalWrite(RW_DIR, HIGH);
    ledcWrite(pwmChannel, speed);
  }
  else {
    digitalWrite(RW_DIR, LOW);
    ledcWrite(pwmChannel, -speed);
  }
}


void driveMotor(int speed, int pin1, int pin2) {
  if (speed > 100) {
    digitalWrite(pin1, HIGH);
    digitalWrite(pin2, LOW);
  } 
  else if (speed < -100) {
    digitalWrite(pin1, LOW);
    digitalWrite(pin2, HIGH);
  } 
  else {
    digitalWrite(pin1, LOW);
    digitalWrite(pin2, LOW);
  }
}