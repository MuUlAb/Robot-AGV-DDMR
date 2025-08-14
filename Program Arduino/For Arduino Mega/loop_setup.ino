void setup() {
  //Serial.begin(115200);
  Serial1.begin(115200);
  Serial1.setTimeout(0);
  
  // ===== MOTOR SETUP =====
  setupMotorPins();
  setupPIDControllers();
  setupEncoderInterrupts();

  setupimu();
  
  lastRPMCalculationTime = millis();
}

void loop() {
  unsigned long currentMillis = millis();

  loopimu();
  
  // Read commands from ESP-01
  readSerial1Commands();
  
  // Process motor commands
  processCommand();
  
  // Run PID control for motors
  runPIDControlLoop();
  
  // Send combined data to ESP-01
  if (currentMillis - previousMillis >= 40) {
    sendCombinedDataToESP01();
    previousMillis = currentMillis;
  }
}