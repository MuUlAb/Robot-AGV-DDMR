#include <math.h>
#include <PID_v2.h>
#include "MPU6050_6Axis_MotionApps20.h"

MPU6050 mpu;

#define EARTH_GRAVITY_MS2 9.80665  //m/s2
#define DEG_TO_RAD        0.017453292519943295769236907684886
#define RAD_TO_DEG        57.295779513082320876798154814105

// ===== MOTOR CONTROL PINS =====
// Pin Definisi untuk Motor Kiri
#define LEFT_MOTOR_ENABLE 32      // LOW = aktif, HIGH = mati
#define LEFT_MOTOR_BRAKE 33       // HIGH = rem aktif, LOW = tidak rem
#define LEFT_MOTOR_DIRECTION 34   // LOW/HIGH untuk arah
#define LEFT_MOTOR_FIXED 35       // Selalu HIGH
#define LEFT_MOTOR_PWM 6          // PWM 0-255
#define LEFT_ENCODER 3            // Encoder pin

// Pin Definisi untuk Motor Kanan  
#define RIGHT_MOTOR_ENABLE 40     // LOW = aktif, HIGH = mati
#define RIGHT_MOTOR_BRAKE 41      // HIGH = rem aktif, LOW = tidak rem
#define RIGHT_MOTOR_DIRECTION 42  // LOW/HIGH untuk arah
#define RIGHT_MOTOR_FIXED 43      // Selalu HIGH
#define RIGHT_MOTOR_PWM 7         // PWM 0-255
#define RIGHT_ENCODER 2           // Encoder pin

/*---MPU6050 Control/Status Variables---*/
bool DMPReady = false;  // Set true if DMP init was successful
uint8_t MPUIntStatus;   // Holds actual interrupt status byte from MPU
uint8_t devStatus;      // Return status after each device operation (0 = success, !0 = error)
uint16_t packetSize;    // Expected DMP packet size (default is 42 bytes)
uint8_t FIFOBuffer[64]; // FIFO storage buffer

/*---MPU6050 Control/Status Variables---*/
Quaternion q;           // [w, x, y, z]         Quaternion container
VectorInt16 aa;         // [x, y, z]            Accel sensor measurements
VectorInt16 gg;         // [x, y, z]            Gyro sensor measurements
VectorInt16 aaWorld;    // [x, y, z]            World-frame accel sensor measurements
VectorInt16 ggWorld;    // [x, y, z]            World-frame gyro sensor measurements
VectorFloat gravity;    // [x, y, z]            Gravity vector
float euler[3];         // [psi, theta, phi]    Euler angle container
float ypr[3];           // [yaw, pitch, roll]   Yaw/Pitch/Roll container and gravity vector

// ===== ROBOT PARAMETERS =====
const float WHEEL_RADIUS = 0.05525;  // meter
const float WHEEL_BASE = 0.253;     // meter
const int TICKS_PER_ROTATION = 893; // ticks per putaran penuh
const float MAX_MOTOR_RPM = 105.7; // RPM maksimal

// ===== MOTOR CONTROL VARIABLES =====
volatile long leftEncoderCount = 0;
volatile long rightEncoderCount = 0;
volatile long lastLeftEncoderCount = 0;
volatile long lastRightEncoderCount = 0;

unsigned long previousMillis = millis();
unsigned long lastRPMCalculationTime = 0;
unsigned long rpmCalculationInterval = 100; // 100 ms untuk respon lebih cepat

float linearVelocity = 0.0;   // m/s
float angularVelocity = 0.0;  // rad/s
String inputBuffer = "";
bool inputComplete = false;

// PID Variabel untuk Motor Kiri & Kanan
double leftSetpoint, leftInput, leftOutput, rightSetpoint, rightInput, rightOutput;

// Parameter PID
double leftAggKp_forward = 1.0, leftAggKi_forward = 2.0, leftAggKd_forward = 0.02;
double leftConsKp_forward = 0.7, leftConsKi_forward = 1.3, leftConsKd_forward = 0.01;
double rightAggKp_forward = 1.0, rightAggKi_forward = 2.0, rightAggKd_forward = 0.02;
double rightConsKp_forward = 0.7, rightConsKi_forward = 1.3, rightConsKd_forward = 0.01;
double leftAggKp_backward = 1.0, leftAggKi_backward = 2.0, leftAggKd_backward = 0.02;
double leftConsKp_backward = 0.7, leftConsKi_backward = 1.3, leftConsKd_backward = 0.01;
double rightAggKp_backward = 1.0, rightAggKi_backward = 2.0, rightAggKd_backward = 0.02;
double rightConsKp_backward = 0.7, rightConsKi_backward = 1.3, rightConsKd_backward = 0.01;

double leftKp_forward, leftKi_forward, leftKd_forward;
double leftKp_backward, leftKi_backward, leftKd_backward;
double rightKp_forward, rightKi_forward, rightKd_forward;
double rightKp_backward, rightKi_backward, rightKd_backward;

PID_v2 leftPID(0.7, 1.3, 0.01, PID::Direct);
PID_v2 rightPID(0.7, 1.3, 0.01, PID::Direct);

const double PID_GAP_THRESHOLD = 15.0;
const float EMA_ALPHA = 0.2;
float filteredLeftRPM = 0;
float filteredRightRPM = 0;

// ===== SYSTEM VARIABLES =====
bool debugMode = false;