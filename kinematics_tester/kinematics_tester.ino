#include <Arduino.h>
#include <NocKinematics.h>

// Kinematics
const int NUM_JOINTS = 3;
const float boneLengths[NUM_JOINTS - 1] = { 5.0, 4.0 };
const float gearRatios[NUM_JOINTS - 1] = { 50.0f, 30.0f };
const float angleOffsets[3] = {0.0f, 0.0f, 0.0f}; // {base, shoulder, elbow}
NocKinematics::FABRIK* armSolver;

// Keeps angle withing range [-PI, PI]
float wrapAngle(float angle) {
  while (angle > PI) angle -= 2.0f * PI;
  while (angle < -PI) angle += 2.0f * PI;
  return angle;
}

// Inverse Kinematics Function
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

  // Add offsets
  float finalBaseRad = wrapAngle(baseRad + angleOffsets[0]);
  float finalShoulderRad = wrapAngle(shoulderPitch + angleOffsets[1]);
  float finalElbowRad = wrapAngle(elbowPitch + angleOffsets[2]);

  // Convert angles to ODrive turns
  float baseTurns = (finalBaseRad / (2.0f * PI)) * gearRatios[0];
  float shoulderTurns = ((finalShoulderRad) / (2.0f * PI)) * gearRatios[1];
  float elbowTurns = ((finalElbowRad) / (2.0f * PI)) * gearRatios[2];

  Serial.println("Joint Positions [0, 1, 2]:");
  Serial.println(finalBaseRad);
  Serial.println(finalShoulderRad);
  Serial.println(finalElbowRad);
  
  Serial.println("Motor Turns [base, shoulder, elbow]:");
  Serial.println(baseTurns);
  Serial.println(shoulderTurns);
  Serial.println(elbowTurns);
}

void setup() {
  Serial.begin(115200);

  armSolver = new NocKinematics::FABRIK(boneLengths, NUM_JOINTS);
  armSolver->setBasePosition(NocCore::Vector3(0, 0, 0));

  updateArm(0, 0, 0);
}

void loop() {
  
}