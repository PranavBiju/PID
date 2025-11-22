#include <micro_ros_arduino.h>
#include <geometry_msgs/msg/twist.h>
#include <std_msgs/msg/int32_multi_array.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <nav_msgs/msg/odometry.h>

#include "cytrons.h"    
#include <Arduino.h>
#include "driver/pcnt.h"

//PINS AND PID THINGS
#define M1_PWM 4
#define M1_DIR 16
#define ENC1_A 25
#define ENC1_B 26





//PCNT SETUP
pcnt_unit_t encUnits[4] = {PCNT_UNIT_0, PCNT_UNIT_1, PCNT_UNIT_2, PCNT_UNIT_3};
volatile int32_t encoderCount[4] = {0, 0, 0, 0};

const float ENCODER_PPR = 240.0f; // <-- EDIT THIS

//ROBOT DATA
const float WHEEL_RADIUS = 0.08f;
const float WHEEL_BASE   = 0.30f;
const float MAX_VEL      = 1.0f;

// boilerplate
rcl_subscription_t subscriber;
rcl_publisher_t publisher;
rcl_publisher_t odom_publisher;
rclc_executor_t executor;
rcl_node_t node;
rcl_allocator_t allocator;
rclc_support_t support;
geometry_msgs__msg__Twist cmd_vel_msg;
std_msgs__msg__Int32MultiArray enc_msg;
nav_msgs__msg__Odometry odom_msg;

// MOTOR OBJECTS
MDD10A motorLF(M1_PWM, M1_DIR, ENC1_A, ENC1_B);


//PID STATE 
struct PIDState {
  long prevPos = 0;
  long prevT_us = 0;
  float eprev = 0.0f;
  float eintegral = 0.0f;
};

PIDState pidLF, pidLR, pidRF, pidRR;


const float KP_LF = 0.0f; const float KI_LF = 0.0f; const float KD_LF = 0.00f;
const float KP_LR = 0.3f; const float KI_LR = 0.6f; const float KD_LR = 0.0002f;
const float KP_RF = 0.3f; const float KI_RF = 0.6f; const float KD_RF = 0.0002f;
const float KP_RR = 0.3f; const float KI_RR = 0.7f; const float KD_RR = 0.0015f;


float x = 0.0f, y = 0.0f, theta = 0.0f;
long prevPosLF = 0, prevPosLR = 0, prevPosRF = 0, prevPosRR = 0;
unsigned long last_odom_time = 0;


const float TEST_VELOCITY = -0.5f;  //Change this value for velocity 


void setupEncoder(pcnt_unit_t unit, int pinA, int pinB) {
  pcnt_config_t pcnt_config = {
    .pulse_gpio_num = pinA,
    .ctrl_gpio_num  = pinB,
    .lctrl_mode     = PCNT_MODE_REVERSE,
    .hctrl_mode     = PCNT_MODE_KEEP,
    .pos_mode       = PCNT_COUNT_INC,
    .neg_mode       = PCNT_COUNT_DEC,
    .counter_h_lim  = 32767,
    .counter_l_lim  = -32768,
    .unit           = unit,
    .channel        = PCNT_CHANNEL_0
  };
  pcnt_unit_config(&pcnt_config);
  pcnt_counter_pause(unit);
  pcnt_counter_clear(unit);
  pcnt_counter_resume(unit);
}

void updateEncoderCounts() {
  for (int i = 0; i < 4; ++i) {
    int16_t val = 0;
    pcnt_get_counter_value(encUnits[i], &val);
    encoderCount[i] = val;
  }
}

inline float linearVelToTicksPerSec(float v_mps) {
  float revs_per_sec = v_mps / (2.0f * PI * WHEEL_RADIUS);
  return revs_per_sec * ENCODER_PPR;
}
inline float ticksPerSecToLinearVel(float ticks_per_sec) {
  float revs_per_sec = ticks_per_sec / ENCODER_PPR;
  float linear_vel = revs_per_sec * (2.0f * PI * WHEEL_RADIUS); // m/s
  return linear_vel;
}


int computePIDandOutput(MDD10A &motor, PIDState &state, long currentPos, long currentTimeUs, float target_ticks_per_sec,
                        float KP, float KI, float KD, bool invertVelocity=false) {
  if (state.prevT_us == 0) {
    state.prevT_us = currentTimeUs;
    state.prevPos = currentPos;
    return 0;
  }
  float deltaT = (currentTimeUs - state.prevT_us) / 1.0e6f;
  if (deltaT <= 0.0f) deltaT = 1e-6f;

  float measured_ticks_per_sec = (float)(currentPos - state.prevPos) / deltaT;

  if (invertVelocity) measured_ticks_per_sec *= -1;

  float e = target_ticks_per_sec - measured_ticks_per_sec;
  float dedt = (e - state.eprev) / deltaT;
  state.eintegral += e * deltaT;

  float pwr = KP * e + KI * state.eintegral + KD * dedt;

  if (pwr > 255.0f) pwr = 255.0f;
  if (pwr < -255.0f) pwr = -255.0f;
  int out = (int)round(pwr);
  if (abs(out) < 1) {
    motor.run(0);  
    out = 0;
  } else {
    motor.run(out);
  }

  state.prevPos = currentPos;
  state.prevT_us = currentTimeUs;
  state.eprev = e;

  return (int)measured_ticks_per_sec;
}


geometry_msgs__msg__Quaternion yawToQuaternion(float yaw) {
  geometry_msgs__msg__Quaternion q;
  q.x = 0.0;
  q.y = 0.0;
  q.z = sin(yaw / 2.0);
  q.w = cos(yaw / 2.0);
  return q;
}


void setup() {
  Serial.begin(115200);
  delay(50);

  pinMode(M1_DIR, OUTPUT);
 
  setupEncoder(encUnits[0], ENC1_A, ENC1_B);


  Serial.println("System Ready: PID constant velocity test via Serial Plotter");
}


void loop() {
  updateEncoderCounts();
  long currTimeUs = micros();

  long posLF = encoderCount[0];
 

  float test_v_LF = TEST_VELOCITY;
  float test_v_LR = TEST_VELOCITY;
  float test_v_RF = TEST_VELOCITY;
  float test_v_RR = TEST_VELOCITY;

  float target_ticks_LF = linearVelToTicksPerSec(test_v_LF);


  int velLF = computePIDandOutput(motorLF, pidLF, posLF, currTimeUs, target_ticks_LF, KP_LF, KI_LF, KD_LF, true);
 
  unsigned long current_time = currTimeUs;
  float dt = (current_time - last_odom_time) / 1.0e6f;
  if (dt <= 0.0f) dt = 1e-6f;
  last_odom_time = current_time;

  long dLF = posLF - prevPosLF;
  
  prevPosLF = posLF;



  float dist = (2.0*PI*WHEEL_RADIUS)*(dLF/ENCODER_PPR);
  
  x += dist;


  Serial.print(ticksPerSecToLinearVel(target_ticks_LF), 3); Serial.print(",");

  Serial.print(",");

  Serial.print(ticksPerSecToLinearVel(velLF)); Serial.print(",");
  

  delay(50);
}