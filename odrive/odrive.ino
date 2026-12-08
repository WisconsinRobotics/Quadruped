#include <Arduino.h>
#include <NocKinematics.h>
#include "ODriveCAN.h"

// CAN
#define CAN_BAUDRATE 250000
#include <FlexCAN_T4.h>
#include "ODriveFlexCAN.hpp"

FlexCAN_T4<CAN1, RX_SIZE_256, TX_SIZE_16> can_intf;

// Kinematics
const int NUM_JOINTS = 3;
float boneLengths[NUM_JOINTS - 1] = { 5.0, 4.0 };
float gearRatios[NUM_JOINTS - 1] = { 50.0f, 30.0f };
NocKinematics::FABRIK* armSolver;

bool setupCan() {
  can_intf.begin();
  can_intf.setBaudRate(CAN_BAUDRATE);
  can_intf.setMaxMB(16);
  can_intf.enableFIFO();
  can_intf.enableFIFOInterrupt();
  can_intf.onReceive(onCanMessage);
  return true;
}

// Instantiate and store ODrive objects
ODriveCAN odrv0(wrap_can_intf(can_intf), 0);
ODriveCAN* odrives[] = { &odrv0 };

struct ODriveUserData {
  Heartbeat_msg_t last_heartbeat;
  bool received_heartbeat = false;
  Get_Encoder_Estimates_msg_t last_feedback;
  bool received_feedback = false;
};

// Keep some application-specific user data for every ODrive.
ODriveUserData odrv0_user_data;

// Called every time a Heartbeat message arrives from the ODrive
void onHeartbeat(Heartbeat_msg_t& msg, void* user_data) {
  ODriveUserData* odrv_user_data = static_cast<ODriveUserData*>(user_data);
  odrv_user_data->last_heartbeat = msg;
  odrv_user_data->received_heartbeat = true;
}

// Called every time a feedback message arrives from the ODrive
void onFeedback(Get_Encoder_Estimates_msg_t& msg, void* user_data) {
  ODriveUserData* odrv_user_data = static_cast<ODriveUserData*>(user_data);
  odrv_user_data->last_feedback = msg;
  odrv_user_data->received_feedback = true;
}

// Called for every message that arrives on the CAN bus
void onCanMessage(const CanMsg& msg) {
  for (auto odrive : odrives) {
    onReceive(msg, *odrive);
  }
}

// Keeps angle withing range [-PI, PI]
float wrapAngle(float angle) {
  while (angle > PI) angle -= 2.0f * PI;
  while (angle < -PI) angle += 2.0f * PI;
  return angle;
}

// 2D Inverse Kinematics Function
void updateArm(float targetX, float targetY, float targetZ) {
  NocCore::Vector3 target(targetX, targetY, targetZ);
  armSolver->solve(target);

  // Joint positions
  NocCore::Vector3 p0 = armSolver->getJointPosition(0);
  NocCore::Vector3 p1 = armSolver->getJointPosition(1);
  NocCore::Vector3 p2 = armSolver->getJointPosition(2);

  // Base rotation using solved end-effector
  float dx = p2.x_val - p0.x_val;
  float dy = p2.y_val - p0.y_val;
  static float lastBaseRad = 0.0f;
  float baseRad = (hypot(dx, dy) > 0.001f) ? atan2(dy, dx) : lastBaseRad; // Only change if the delta is significant
  lastBaseRad = baseRad;

  // Signed projection onto the arm's 2D reaching plane
  float cosBase = cos(baseRad);
  float sinBase = sin(baseRad);
  float r1 = (p1.x_val - p0.x_val) * cosBase + (p1.y_val - p0.y_val) * sinBase; // Joint 1 horizontal pos accounting for turned base
  float r2 = dx * cosBase + dy * sinBase; // Joint 2 horizontal pos accounting for turned base

  // Calculate pitch angles
  float shoulderPitch = atan2(p1.z_val - p0.z_val, r1);
  float elbowPitch = wrapAngle(atan2(p2.z_val - p1.z_val, r2 - r1) - shoulderPitch);

  // Convert angles to ODrive turns
  float baseTurns = (baseRad / (2.0f * PI)) * gearRatios[0];
  float shoulderTurns = ((shoulderPitch) / (2.0f * PI)) * gearRatios[1];
  float elbowTurns = ((elbowPitch) / (2.0f * PI)) * gearRatios[2];

  // TODO Send turns over CAN
  odrv0.setPosition(baseTurns);
  //odrv1.setPosition(shoulderTurns);
  //odrv2.setPosition(elbowTurns);
}

void setup() {
  Serial.begin(115200);

  armSolver = new NocKinematics::FABRIK(boneLengths, NUM_JOINTS);
  armSolver->setBasePosition(NocCore::Vector3(0, 0, 0));

  updateArm(0, 0, 0);

  // Register callbacks for the heartbeat and encoder feedback messages
  odrv0.onFeedback(onFeedback, &odrv0_user_data);
  odrv0.onStatus(onHeartbeat, &odrv0_user_data);

  // Configure and initialize the CAN bus interface
  if (!setupCan()) {
    Serial.println("CAN failed to initialize: reset required");
    while (true)
      ;
  }

  // Initialize kinematics
  armSolver = new NocKinematics::FABRIK(boneLengths, NUM_JOINTS);
  armSolver->setBasePosition(NocCore::Vector3(0, 0, 0));

  Serial.println("Waiting for ODrive...");
  while (!odrv0_user_data.received_heartbeat) {
    pumpEvents(can_intf);
  }

  Serial.println("found ODrive");

  Serial.println("Enabling closed loop control...");
  while (odrv0_user_data.last_heartbeat.Axis_State != ODriveAxisState::AXIS_STATE_CLOSED_LOOP_CONTROL) {
    odrv0.clearErrors();
    delay(1);
    odrv0.setState(ODriveAxisState::AXIS_STATE_CLOSED_LOOP_CONTROL);
    for (int i = 0; i < 15; ++i) {
      delay(10);
      pumpEvents(can_intf);
    }
  }

  Serial.println("ODrive running!");
}

void loop() {
  pumpEvents(can_intf);

  odrv0.setPosition(10, 2);
}