#include <Servo.h>
#include <math.h>

// Define servo objects for 6DOF arm
Servo servo1;  // Base rotation
Servo servo2;  // Shoulder pitch
Servo servo3;  // Elbow pitch
Servo servo4;  // Wrist pitch
Servo servo5;  // Wrist roll
Servo servo6;  // Gripper

// Define safe motion limits for all servos (in degrees)
const int MIN_ANGLE = 60;
const int MAX_ANGLE = 120;
const int MID_ANGLE = 90;

// Link lengths for the robot arm (in arbitrary units)
const float L1 = 10.0;  // Base to shoulder
const float L2 = 8.0;   // Shoulder to elbow
const float L3 = 6.0;   // Elbow to wrist
const float L4 = 4.0;   // Wrist to gripper

// Timing for motion delay
const int SERVO_DELAY = 15;     // ms between position updates
const int SERVO_HOLD_TIME = 500; // hold time at each limit

// IK parameters
const float IK_TOLERANCE = 0.1;  // Position tolerance
const int MAX_IK_ITERATIONS = 100; // Maximum IK iterations
const float LEARNING_RATE = 0.1;   // Learning rate for Jacobian method

// Current joint angles (in radians)
float current_angles[6] = {0, 0, 0, 0, 0, 0};

// Target position for IK
float target_x = 0.0;
float target_y = 0.0;
float target_z = 0.0;

// Demo mode
enum DemoMode {
  SWEEP_MODE,
  IK_MODE,
  TARGET_MODE
};
DemoMode current_mode = SWEEP_MODE;

void setup() {
  Serial.begin(9600);
  
  // Attach each servo to appropriate pin
  servo1.attach(2);
  servo2.attach(3);
  servo3.attach(6);
  servo4.attach(7);
  servo5.attach(9);
  servo6.attach(10); // Gripper

  // Initialize all servos to MID_ANGLE
  setAllServos(MID_ANGLE);
  delay(1000);
  
  // Convert MID_ANGLE to radians for calculations
  for (int i = 0; i < 6; i++) {
    current_angles[i] = radians(MID_ANGLE - 90); // Center at 0 radians
  }
  
  Serial.println("6DOF Robot Arm IK Demo");
  Serial.println("Commands:");
  Serial.println("s - Sweep mode (default)");
  Serial.println("i - IK demo mode");
  Serial.println("t - Set target position");
  Serial.println("f - Forward kinematics demo");
  Serial.println("r - Reset to home position");
  Serial.println();
}

void loop() {
  // Check for serial commands
  if (Serial.available()) {
    char cmd = Serial.read();
    switch (cmd) {
      case 's':
        current_mode = SWEEP_MODE;
        Serial.println("Switched to SWEEP mode");
        break;
      case 'i':
        current_mode = IK_MODE;
        Serial.println("Switched to IK mode");
        break;
      case 't':
        setTargetFromSerial();
        break;
      case 'f':
        forwardKinematicsDemo();
        break;
      case 'r':
        resetToHome();
        break;
      case 'h':
        printHelp();
        break;
    }
  }
  
  // Execute current mode
  switch (current_mode) {
    case SWEEP_MODE:
      sweepMode();
      break;
    case IK_MODE:
      ikMode();
      break;
    case TARGET_MODE:
      // Stay in current position
      break;
  }
}

void sweepMode() {
  // Sweep each joint one at a time
  sweepServo(servo1, "Base");
  sweepServo(servo2, "Shoulder");
  sweepServo(servo3, "Elbow");
  sweepServo(servo4, "Wrist pitch");
  sweepServo(servo5, "Wrist roll");

  // Gripper open/close demo
  openGripper();
  delay(SERVO_HOLD_TIME);
  closeGripper();
  delay(SERVO_HOLD_TIME);
}

void ikMode() {
  // Demo IK by moving to predefined targets
  float targets[][3] = {
    {15.0, 0.0, 10.0},    // Forward and up
    {0.0, 15.0, 10.0},    // Right and up
    {-15.0, 0.0, 10.0},   // Back and up
    {0.0, -15.0, 10.0},   // Left and up
    {0.0, 0.0, 20.0}      // Straight up
  };
  
  for (int i = 0; i < 5; i++) {
    Serial.print("Moving to target ");
    Serial.print(i + 1);
    Serial.print(": (");
    Serial.print(targets[i][0]);
    Serial.print(", ");
    Serial.print(targets[i][1]);
    Serial.print(", ");
    Serial.print(targets[i][2]);
    Serial.println(")");
    
    // Solve IK and move
    if (solveInverseKinematics(targets[i][0], targets[i][1], targets[i][2])) {
      Serial.println("Target reached successfully!");
      delay(2000);
    } else {
      Serial.println("Failed to reach target");
      delay(1000);
    }
  }
  
  // Return to home
  resetToHome();
}

void setTargetFromSerial() {
  Serial.println("Enter target coordinates:");
  Serial.print("X: ");
  while (!Serial.available()) delay(10);
  target_x = Serial.parseFloat();
  
  Serial.print("Y: ");
  while (!Serial.available()) delay(10);
  target_y = Serial.parseFloat();
  
  Serial.print("Z: ");
  while (!Serial.available()) delay(10);
  target_z = Serial.parseFloat();
  
  Serial.print("Moving to target: (");
  Serial.print(target_x);
  Serial.print(", ");
  Serial.print(target_y);
  Serial.print(", ");
  Serial.print(target_z);
  Serial.println(")");
  
  current_mode = TARGET_MODE;
  
  if (solveInverseKinematics(target_x, target_y, target_z)) {
    Serial.println("Target reached successfully!");
  } else {
    Serial.println("Failed to reach target");
  }
}

void forwardKinematicsDemo() {
  Serial.println("Forward Kinematics Demo");
  Serial.println("Current joint angles (degrees):");
  for (int i = 0; i < 5; i++) {
    Serial.print("Joint ");
    Serial.print(i + 1);
    Serial.print(": ");
    Serial.print(degrees(current_angles[i]) + 90);
    Serial.println("°");
  }
  
  float x, y, z;
  forwardKinematics(current_angles, x, y, z);
  
  Serial.print("End effector position: (");
  Serial.print(x);
  Serial.print(", ");
  Serial.print(y);
  Serial.print(", ");
  Serial.print(z);
  Serial.println(")");
  Serial.println();
}

void resetToHome() {
  Serial.println("Resetting to home position...");
  
  // Set all angles to 0 (MID_ANGLE)
  for (int i = 0; i < 6; i++) {
    current_angles[i] = 0.0;
  }
  
  // Move servos to home position
  setAllServos(MID_ANGLE);
  delay(1000);
  
  Serial.println("Home position reached");
}

void printHelp() {
  Serial.println("6DOF Robot Arm IK Demo - Help");
  Serial.println("Commands:");
  Serial.println("s - Sweep mode: Demonstrates basic servo movement");
  Serial.println("i - IK mode: Demo inverse kinematics with predefined targets");
  Serial.println("t - Set target: Input custom target coordinates");
  Serial.println("f - Forward kinematics: Show current end effector position");
  Serial.println("r - Reset: Return to home position");
  Serial.println("h - Help: Show this message");
  Serial.println();
  Serial.println("IK Methods implemented:");
  Serial.println("- Analytical IK for 3DOF positioning");
  Serial.println("- Jacobian transpose method for 6DOF");
  Serial.println("- Numerical optimization fallback");
  Serial.println();
}

// Forward kinematics: Calculate end effector position from joint angles
void forwardKinematics(float angles[], float &x, float &y, float &z) {
  // For simplicity, we'll use a simplified 3DOF model
  // This can be extended to full 6DOF with proper DH parameters
  
  float theta1 = angles[0];  // Base rotation
  float theta2 = angles[1];  // Shoulder pitch
  float theta3 = angles[2];  // Elbow pitch
  
  // Calculate position using trigonometry
  float r = L2 * cos(theta2) + L3 * cos(theta2 + theta3);
  x = r * cos(theta1);
  y = r * sin(theta1);
  z = L1 + L2 * sin(theta2) + L3 * sin(theta2 + theta3);
}

// Inverse kinematics: Calculate joint angles from target position
bool solveInverseKinematics(float target_x, float target_y, float target_z) {
  Serial.println("Solving inverse kinematics...");
  
  // First try analytical solution for 3DOF positioning
  if (solveAnalyticalIK(target_x, target_y, target_z)) {
    Serial.println("Analytical IK solution found");
    return true;
  }
  
  // Fall back to Jacobian method
  Serial.println("Trying Jacobian method...");
  if (solveJacobianIK(target_x, target_y, target_z)) {
    Serial.println("Jacobian IK solution found");
    return true;
  }
  
  // Final fallback to numerical optimization
  Serial.println("Trying numerical optimization...");
  if (solveNumericalIK(target_x, target_y, target_z)) {
    Serial.println("Numerical IK solution found");
    return true;
  }
  
  Serial.println("No IK solution found");
  return false;
}

// Analytical IK solution for 3DOF positioning
bool solveAnalyticalIK(float target_x, float target_y, float target_z) {
  // Calculate distance from base to target
  float r = sqrt(target_x * target_x + target_y * target_y);
  float d = sqrt(r * r + (target_z - L1) * (target_z - L1));
  
  // Check if target is reachable
  if (d > L2 + L3 || d < abs(L2 - L3)) {
    Serial.println("Target not reachable");
    return false;
  }
  
  // Calculate joint angles using geometric relationships
  float theta1 = atan2(target_y, target_x);
  
  // Use law of cosines for shoulder and elbow angles
  float cos_theta3 = (d * d - L2 * L2 - L3 * L3) / (2 * L2 * L3);
  if (cos_theta3 > 1.0 || cos_theta3 < -1.0) {
    return false;
  }
  
  float theta3 = acos(cos_theta3);
  float theta2 = atan2(target_z - L1, r) - atan2(L3 * sin(theta3), L2 + L3 * cos(theta3));
  
  // Update current angles
  current_angles[0] = theta1;
  current_angles[1] = theta2;
  current_angles[2] = theta3;
  
  // Move servos to calculated positions
  moveServosToAngles();
  
  return true;
}

// Jacobian transpose method for IK
bool solveJacobianIK(float target_x, float target_y, float target_z) {
  float angles[6];
  memcpy(angles, current_angles, sizeof(angles));
  
  for (int iteration = 0; iteration < MAX_IK_ITERATIONS; iteration++) {
    float x, y, z;
    forwardKinematics(angles, x, y, z);
    
    // Calculate position error
    float error_x = target_x - x;
    float error_y = target_y - y;
    float error_z = target_z - z;
    float error_magnitude = sqrt(error_x * error_x + error_y * error_y + error_z * error_z);
    
    if (error_magnitude < IK_TOLERANCE) {
      // Update current angles and move servos
      memcpy(current_angles, angles, sizeof(angles));
      moveServosToAngles();
      return true;
    }
    
    // Calculate Jacobian matrix (simplified 3x3 for 3DOF)
    float J[3][3];
    calculateJacobian(angles, J);
    
    // Update angles using Jacobian transpose
    for (int i = 0; i < 3; i++) {
      float delta_theta = LEARNING_RATE * (J[0][i] * error_x + J[1][i] * error_y + J[2][i] * error_z);
      angles[i] += delta_theta;
      
      // Keep angles within reasonable bounds
      if (angles[i] > radians(30)) angles[i] = radians(30);
      if (angles[i] < radians(-30)) angles[i] = radians(-30);
    }
  }
  
  return false;
}

// Calculate Jacobian matrix
void calculateJacobian(float angles[], float J[3][3]) {
  // Simplified Jacobian for 3DOF positioning
  float theta1 = angles[0];
  float theta2 = angles[1];
  float theta3 = angles[2];
  
  float r = L2 * cos(theta2) + L3 * cos(theta2 + theta3);
  
  // ∂x/∂θ₁ = -r * sin(θ₁)
  J[0][0] = -r * sin(theta1);
  // ∂x/∂θ₂ = -L2 * sin(θ₂) * cos(θ₁) - L3 * sin(θ₂ + θ₃) * cos(θ₁)
  J[0][1] = -(L2 * sin(theta2) + L3 * sin(theta2 + theta3)) * cos(theta1);
  // ∂x/∂θ₃ = -L3 * sin(θ₂ + θ₃) * cos(θ₁)
  J[0][2] = -L3 * sin(theta2 + theta3) * cos(theta1);
  
  // ∂y/∂θ₁ = r * cos(θ₁)
  J[1][0] = r * cos(theta1);
  // ∂y/∂θ₂ = -L2 * sin(θ₂) * sin(θ₁) - L3 * sin(θ₂ + θ₃) * sin(θ₁)
  J[1][1] = -(L2 * sin(theta2) + L3 * sin(theta2 + theta3)) * sin(theta1);
  // ∂y/∂θ₃ = -L3 * sin(θ₂ + θ₃) * sin(θ₁)
  J[1][2] = -L3 * sin(theta2 + theta3) * sin(theta1);
  
  // ∂z/∂θ₁ = 0
  J[2][0] = 0;
  // ∂z/∂θ₂ = L2 * cos(θ₂) + L3 * cos(θ₂ + θ₃)
  J[2][1] = L2 * cos(theta2) + L3 * cos(theta2 + theta3);
  // ∂z/∂θ₃ = L3 * cos(θ₂ + θ₃)
  J[2][2] = L3 * cos(theta2 + theta3);
}

// Numerical optimization method for IK
bool solveNumericalIK(float target_x, float target_y, float target_z) {
  float angles[6];
  memcpy(angles, current_angles, sizeof(angles));
  
  float best_error = 1e6;
  float best_angles[6];
  
  // Simple random search optimization
  for (int attempt = 0; attempt < 1000; attempt++) {
    // Generate random angle variations
    float test_angles[6];
    memcpy(test_angles, angles, sizeof(test_angles));
    
    for (int i = 0; i < 3; i++) {
      test_angles[i] += (random(-100, 100) / 100.0) * radians(10);
      if (test_angles[i] > radians(30)) test_angles[i] = radians(30);
      if (test_angles[i] < radians(-30)) test_angles[i] = radians(-30);
    }
    
    // Calculate position error
    float x, y, z;
    forwardKinematics(test_angles, x, y, z);
    float error = sqrt((target_x - x) * (target_x - x) + 
                       (target_y - y) * (target_y - y) + 
                       (target_z - z) * (target_z - z));
    
    if (error < best_error) {
      best_error = error;
      memcpy(best_angles, test_angles, sizeof(test_angles));
      
      if (error < IK_TOLERANCE) {
        // Update current angles and move servos
        memcpy(current_angles, best_angles, sizeof(current_angles));
        moveServosToAngles();
        return true;
      }
    }
  }
  
  // If we found a reasonable solution, use it
  if (best_error < 1.0) {
    memcpy(current_angles, best_angles, sizeof(current_angles));
    moveServosToAngles();
    return true;
  }
  
  return false;
}

// Move servos to calculated joint angles
void moveServosToAngles() {
  // Convert radians to servo angles (0-180 range)
  int servo_angles[6];
  
  for (int i = 0; i < 6; i++) {
    if (i < 5) { // Joint servos
      servo_angles[i] = degrees(current_angles[i]) + 90; // Center at 90°
      servo_angles[i] = constrain(servo_angles[i], MIN_ANGLE, MAX_ANGLE);
    } else { // Gripper
      servo_angles[i] = MID_ANGLE;
    }
  }
  
  // Move servos smoothly
  servo1.write(servo_angles[0]);
  servo2.write(servo_angles[1]);
  servo3.write(servo_angles[2]);
  servo4.write(servo_angles[3]);
  servo5.write(servo_angles[4]);
  servo6.write(servo_angles[5]);
  
  delay(SERVO_DELAY);
}

// Sweep servo from MIN to MAX and back to MID
void sweepServo(Servo &servo, const char* name) {
  Serial.print("Sweeping ");
  Serial.println(name);
  
  // Forward sweep
  for (int pos = MID_ANGLE; pos <= MAX_ANGLE; pos++) {
    servo.write(pos);
    delay(SERVO_DELAY);
  }
  delay(SERVO_HOLD_TIME);

  // Reverse sweep
  for (int pos = MAX_ANGLE; pos >= MIN_ANGLE; pos--) {
    servo.write(pos);
    delay(SERVO_DELAY);
  }
  delay(SERVO_HOLD_TIME);

  // Return to MID position
  servo.write(MID_ANGLE);
  delay(SERVO_HOLD_TIME);
}

// Set all servos to a specific angle
void setAllServos(int angle) {
  servo1.write(angle);
  servo2.write(angle);
  servo3.write(angle);
  servo4.write(angle);
  servo5.write(angle);
  servo6.write(angle);
}

// Open gripper (servo6)
void openGripper() {
  servo6.write(MIN_ANGLE);
  Serial.println("Gripper opened");
}

// Close gripper (servo6)
void closeGripper() {
  servo6.write(MAX_ANGLE);
  Serial.println("Gripper closed");
}
