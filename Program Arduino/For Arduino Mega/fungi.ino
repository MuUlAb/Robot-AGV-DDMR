// ===== MOTOR CONTROL FUNCTIONS =====
void setupMotorPins() {
  pinMode(LEFT_MOTOR_ENABLE, OUTPUT);
  pinMode(LEFT_MOTOR_BRAKE, OUTPUT);
  pinMode(LEFT_MOTOR_DIRECTION, OUTPUT);
  pinMode(LEFT_MOTOR_FIXED, OUTPUT);
  pinMode(LEFT_MOTOR_PWM, OUTPUT);
  pinMode(LEFT_ENCODER, INPUT_PULLUP);

  pinMode(RIGHT_MOTOR_ENABLE, OUTPUT);
  pinMode(RIGHT_MOTOR_BRAKE, OUTPUT);
  pinMode(RIGHT_MOTOR_DIRECTION, OUTPUT);
  pinMode(RIGHT_MOTOR_FIXED, OUTPUT);
  pinMode(RIGHT_MOTOR_PWM, OUTPUT);
  pinMode(RIGHT_ENCODER, INPUT_PULLUP);

  digitalWrite(LEFT_MOTOR_FIXED, HIGH);
  digitalWrite(RIGHT_MOTOR_FIXED, HIGH);
  digitalWrite(LEFT_MOTOR_ENABLE, HIGH);
  digitalWrite(LEFT_MOTOR_BRAKE, LOW);
  digitalWrite(RIGHT_MOTOR_ENABLE, HIGH);
  digitalWrite(RIGHT_MOTOR_BRAKE, LOW);
}

void setupPIDControllers() {
  leftKp_forward = leftConsKp_forward;
  leftKi_forward = leftConsKi_forward;
  leftKd_forward = leftConsKd_forward;
  leftKp_backward = leftConsKp_backward;
  leftKi_backward = leftConsKi_backward;
  leftKd_backward = leftConsKd_backward;
  rightKp_forward = rightConsKp_forward;
  rightKi_forward = rightConsKi_forward;
  rightKd_forward = rightConsKd_forward;
  rightKp_backward = rightConsKp_backward;
  rightKi_backward = rightConsKi_backward;
  rightKd_backward = rightConsKd_backward;

  leftSetpoint = 0;
  rightSetpoint = 0;
  leftInput = 0;
  rightInput = 0;

  leftPID.Start(leftInput, 0, leftSetpoint);
  leftPID.SetSampleTime(100);
  leftPID.SetOutputLimits(-255, 255);

  rightPID.Start(rightInput, 0, rightSetpoint);
  rightPID.SetSampleTime(100);
  rightPID.SetOutputLimits(-255, 255);
}

void setupEncoderInterrupts() {
  attachInterrupt(digitalPinToInterrupt(LEFT_ENCODER), leftEncoderISR, RISING);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENCODER), rightEncoderISR, RISING);
}

void leftEncoderISR() {
  leftEncoderCount += digitalRead(LEFT_MOTOR_DIRECTION) ? -1 : 1;
}

void rightEncoderISR() {
  rightEncoderCount += digitalRead(RIGHT_MOTOR_DIRECTION) ? 1 : -1;
}

// ===== COMMUNICATION FUNCTIONS =====
void readSerial1Commands() {
  while (Serial1.available()) {
    char inChar = (char)Serial1.read();
    
    if (inChar == '\n' || inChar == '\r') {
      if (inputBuffer.length() > 0) {
        inputComplete = true;
        if (debugMode) {
          Serial.print("Received: ");
          Serial.println(inputBuffer);
        }
      }
      break;
    }
    
    inputBuffer += inChar;
  }
}

void sendCombinedDataToESP01() {
  // Read encoder data
  int leftCount, rightCount;
  noInterrupts();
  leftCount = leftEncoderCount;
  rightCount = rightEncoderCount;
  interrupts();

  // Always send motor data
  String message = String(leftCount) + "," + String(rightCount) + "," +
                   String(aaWorld.x * mpu.get_acce_resolution() * EARTH_GRAVITY_MS2) + "," + String(aaWorld.y * mpu.get_acce_resolution() * EARTH_GRAVITY_MS2) + "," + String(aaWorld.z * mpu.get_acce_resolution() * EARTH_GRAVITY_MS2) + "," +
                   String(ggWorld.z * mpu.get_gyro_resolution() * DEG_TO_RAD) + "," +
                   String(ypr[0] * 180/M_PI);
  
  
  // Send to ESP-01
  Serial1.println(message);
  
  // Debug output
  if (debugMode) {
    Serial.print("Sent: ");
    if (message.length() > 100) {
      Serial.print(message.substring(0, 100));
      Serial.println("...");
    } else {
      Serial.println(message);
    }
  }
}

// ===== MOTOR CONTROL PROCESSING =====
void processCommand() {
  if (!inputComplete) return;

  if (debugMode) {
    Serial.print("Processing command: '");
    Serial.print(inputBuffer);
    Serial.println("'");
  }

  if (inputBuffer.startsWith("c ")) {
    // Motor control command (unchanged)
    int commaIndex = inputBuffer.indexOf(',');
    if (commaIndex != -1) {
      linearVelocity = inputBuffer.substring(2, commaIndex).toFloat();
      angularVelocity = inputBuffer.substring(commaIndex + 1).toFloat();

      float leftWheelVel = 0, rightWheelVel = 0;
      calculateWheelVelocities(linearVelocity, angularVelocity, leftWheelVel, rightWheelVel);
      setMotorVelocitiesPID(leftWheelVel, rightWheelVel);

      Serial.print("Linear: ");
      Serial.print(linearVelocity);
      Serial.print(" m/s, Angular: ");
      Serial.print(angularVelocity);
      Serial.println(" rad/s");
    }
  } 
  else if (inputBuffer.startsWith("stop")) {
    linearVelocity = 0.0;
    angularVelocity = 0.0;
    setMotorVelocitiesPID(0, 0);
    Serial.println("Robot stopped");
  } 
  else if (inputBuffer.startsWith("debug")) {
    debugMode = !debugMode;
    Serial.print("Debug mode: ");
    Serial.println(debugMode ? "ON" : "OFF");
  }

  inputBuffer = "";
  inputComplete = false;
}

void calculateWheelVelocities(float linear, float angular, float& leftWheelVel, float& rightWheelVel) {
  float rpmConstant = 172.9;
  leftWheelVel = (linear - (angular * WHEEL_BASE / 2.0)) * rpmConstant;
  rightWheelVel = (linear + (angular * WHEEL_BASE / 2.0)) * rpmConstant;
}

float constrainRPM(float targetRPM) {
  if (targetRPM > MAX_MOTOR_RPM) return MAX_MOTOR_RPM;
  else if (targetRPM < -MAX_MOTOR_RPM) return -MAX_MOTOR_RPM;
  return targetRPM;
}

void setMotorVelocitiesPID(float leftRPMTarget, float rightRPMTarget) {
  leftSetpoint = constrainRPM(leftRPMTarget);
  rightSetpoint = constrainRPM(rightRPMTarget);
  leftPID.Setpoint(leftSetpoint);
  rightPID.Setpoint(rightSetpoint);
}

float calculateRPM(long currentCount, long lastCount, unsigned long interval) {
  long deltaTicks = currentCount - lastCount;
  float rotations = (float)abs(deltaTicks) / TICKS_PER_ROTATION;
  float rpm = (rotations * 60000.0) / interval;
  return (deltaTicks >= 0) ? rpm : -rpm;
}

float applyEMA(float previousValue, float newValue, float alpha) {
  return alpha * newValue + (1 - alpha) * previousValue;
}

void runPIDControlLoop() {
  unsigned long currentTime = millis();
  if (currentTime - lastRPMCalculationTime >= rpmCalculationInterval) {
    noInterrupts();
    long currentLeftCount = leftEncoderCount;
    long currentRightCount = rightEncoderCount;
    unsigned long interval = currentTime - lastRPMCalculationTime;
    lastRPMCalculationTime = currentTime;
    interrupts();

    float leftMotorRPM = calculateRPM(currentLeftCount, lastLeftEncoderCount, interval);
    float rightMotorRPM = calculateRPM(currentRightCount, lastRightEncoderCount, interval);

    filteredLeftRPM = applyEMA(filteredLeftRPM, leftMotorRPM, EMA_ALPHA);
    filteredRightRPM = applyEMA(filteredRightRPM, rightMotorRPM, EMA_ALPHA);

    lastLeftEncoderCount = currentLeftCount;
    lastRightEncoderCount = currentRightCount;

    leftInput = filteredLeftRPM;
    rightInput = filteredRightRPM;

    updatePIDParameters();
    
    // Set PID tunings based on direction
    if (leftSetpoint < 0) {
      leftPID.SetTunings(leftKp_backward, leftKi_backward, leftKd_backward);
    } else {
      leftPID.SetTunings(leftKp_forward, leftKi_forward, leftKd_forward);
    }

    if (rightSetpoint < 0) {
      rightPID.SetTunings(rightKp_backward, rightKi_backward, rightKd_backward);
    } else {
      rightPID.SetTunings(rightKp_forward, rightKi_forward, rightKd_forward);
    }
    
    leftPID.Setpoint(leftSetpoint);
    rightPID.Setpoint(rightSetpoint);
    
    leftOutput = leftPID.Run(leftInput);
    rightOutput = rightPID.Run(rightInput);

    setMotorOutput(leftOutput, rightOutput);
  }
}

void updatePIDParameters() {
  double leftGapError = abs(leftSetpoint - leftInput);
  
  if (leftSetpoint < 0) {
    if (leftGapError > PID_GAP_THRESHOLD) {
      leftKp_backward = leftAggKp_backward;
      leftKi_backward = leftAggKi_backward;
      leftKd_backward = leftAggKd_backward;
    } else {
      leftKp_backward = leftConsKp_backward;
      leftKi_backward = leftConsKi_backward;
      leftKd_backward = leftConsKd_backward;
    }
  } else {
    if (leftGapError > PID_GAP_THRESHOLD) {
      leftKp_forward = leftAggKp_forward;
      leftKi_forward = leftAggKi_forward;
      leftKd_forward = leftAggKd_forward;
    } else {
      leftKp_forward = leftConsKp_forward;
      leftKi_forward = leftConsKi_forward;
      leftKd_forward = leftConsKd_forward;
    }
  }
  
  double rightGapError = abs(rightSetpoint - rightInput);
  
  if (rightSetpoint < 0) {
    if (rightGapError > PID_GAP_THRESHOLD) {
      rightKp_backward = rightAggKp_backward;
      rightKi_backward = rightAggKi_backward;
      rightKd_backward = rightAggKd_backward;
    } else {
      rightKp_backward = rightConsKp_backward;
      rightKi_backward = rightConsKi_backward;
      rightKd_backward = rightConsKd_backward;
    }
  } else {
    if (rightGapError > PID_GAP_THRESHOLD) {
      rightKp_forward = rightAggKp_forward;
      rightKi_forward = rightAggKi_forward;
      rightKd_forward = rightAggKd_forward;
    } else {
      rightKp_forward = rightConsKp_forward;
      rightKi_forward = rightConsKi_forward;
      rightKd_forward = rightConsKd_forward;
    }
  }
}

void setMotorOutput(int leftPWM, int rightPWM) {
  if (abs(leftPWM) < 10 && abs(rightPWM) < 10) {
    digitalWrite(LEFT_MOTOR_ENABLE, HIGH);
    digitalWrite(RIGHT_MOTOR_ENABLE, HIGH);
    digitalWrite(LEFT_MOTOR_BRAKE, HIGH);
    digitalWrite(RIGHT_MOTOR_BRAKE, HIGH);
    return;
  }

  digitalWrite(LEFT_MOTOR_ENABLE, LOW);
  digitalWrite(RIGHT_MOTOR_ENABLE, LOW);
  digitalWrite(LEFT_MOTOR_BRAKE, LOW);
  digitalWrite(RIGHT_MOTOR_BRAKE, LOW);
  
  if (leftPWM > 0) {
    digitalWrite(LEFT_MOTOR_DIRECTION, LOW);
  } else {
    digitalWrite(LEFT_MOTOR_DIRECTION, HIGH);
  }
  
  if (rightPWM > 0) {
    digitalWrite(RIGHT_MOTOR_DIRECTION, HIGH);
  } else {
    digitalWrite(RIGHT_MOTOR_DIRECTION, LOW);
  }
  
  analogWrite(LEFT_MOTOR_PWM, abs(leftPWM));
  analogWrite(RIGHT_MOTOR_PWM, abs(rightPWM));
}

int getFreeMemory() {
  extern int __heap_start, *__brkval;
  int v;
  return (int) &v - (__brkval == 0 ? (int) &__heap_start : (int) __brkval);
}

void setupimu() {
  #if I2CDEV_IMPLEMENTATION == I2CDEV_ARDUINO_WIRE
    Wire.begin();
    Wire.setClock(400000); // 400kHz I2C clock. Comment on this line if having compilation difficulties
    Wire.setWireTimeout(3000, true);
  #elif I2CDEV_IMPLEMENTATION == I2CDEV_BUILTIN_FASTWIRE
    Fastwire::setup(400, true);
  #endif
  mpu.initialize();
  if(mpu.testConnection() == false){
    //Serial.println("MPU6050 connection failed");
    while(true);
  }
  else {
    //Serial.println("MPU6050 connection successful");
  }
  devStatus = mpu.dmpInitialize();

  /* Making sure it worked (returns 0 if so) */ 
  if (devStatus == 0) {
    mpu.CalibrateAccel(7);  // Calibration Time: generate offsets and calibrate our MPU6050
    mpu.CalibrateGyro(7);
    mpu.PrintActiveOffsets();
    mpu.setDMPEnabled(true);

    MPUIntStatus = mpu.getIntStatus();

    /* Set the DMP Ready flag so the main loop() function knows it is okay to use it */
    //Serial.println(F("DMP ready! Waiting for first interrupt..."));
    DMPReady = true;
    packetSize = mpu.dmpGetFIFOPacketSize(); //Get expected DMP packet size for later comparison
  }
}

void loopimu() {
  if (!DMPReady) return;
  if (mpu.dmpGetCurrentFIFOPacket(FIFOBuffer)) {
    mpu.dmpGetQuaternion(&q, FIFOBuffer);
    mpu.dmpGetGravity(&gravity, &q);
    mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);
    mpu.dmpGetAccel(&aa, FIFOBuffer);
    mpu.dmpConvertToWorldFrame(&aaWorld, &aa, &q);
    mpu.dmpGetGyro(&gg, FIFOBuffer);
    mpu.dmpConvertToWorldFrame(&ggWorld, &gg, &q);
  }
}