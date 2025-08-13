# Arduino 6DOF Robot Arm Inverse Kinematics Demo

This Arduino sketch demonstrates inverse kinematics (IK) for a 6-degree-of-freedom robotic arm using servo motors. The code implements multiple IK algorithms and provides an interactive demonstration of how robots solve the problem of positioning their end-effector at desired locations.

## 🚀 Features

- **6DOF Robot Arm Control**: Full control of base, shoulder, elbow, wrist pitch, wrist roll, and gripper
- **Multiple IK Methods**: 
  - Analytical IK for 3DOF positioning
  - Jacobian transpose method for 6DOF
  - Numerical optimization fallback
- **Interactive Demo Modes**:
  - Sweep mode: Basic servo movement demonstration
  - IK mode: Automatic movement to predefined targets
  - Target mode: Custom target positioning
- **Real-time Feedback**: Serial monitor output showing IK solutions and arm status
- **Safety Features**: Servo angle limits and smooth motion control

## 🔧 Hardware Requirements

### Components
- **Arduino Board**: Arduino Uno, Nano, or compatible
- **Servo Motors**: 6x standard servo motors (e.g., SG90, MG996R)
- **Power Supply**: 5V power supply capable of supplying current for all servos
- **Robot Arm**: 6DOF robotic arm kit or custom-built arm
- **Breadboard & Wires**: For connections

### Pin Connections
```
Servo 1 (Base)      → Pin 2
Servo 2 (Shoulder)  → Pin 3
Servo 3 (Elbow)     → Pin 6
Servo 4 (Wrist P)   → Pin 7
Servo 5 (Wrist R)   → Pin 9
Servo 6 (Gripper)   → Pin 10
```

### Power Requirements
- **Voltage**: 5V DC
- **Current**: Depends on servo specifications
  - Small servos (SG90): ~100-200mA each
  - Standard servos (MG996R): ~500-1000mA each
  - **Total**: 3-6A for all servos (use external power supply)

## 📋 Installation & Setup

### 1. Hardware Assembly
1. Mount servos on your robot arm according to the joint configuration
2. Connect servo signal wires to Arduino pins as specified above
3. Connect servo power wires to external 5V power supply
4. Connect Arduino ground to power supply ground
5. Ensure proper mechanical alignment and secure mounting

### 2. Software Setup
1. Install Arduino IDE
2. Install Servo library (usually included with Arduino IDE)
3. Open `arduino_6dof_ik.ino` in Arduino IDE
4. Select correct board and port
5. Upload the sketch to your Arduino

### 3. Configuration
Adjust these constants in the code for your specific arm:

```cpp
// Link lengths (in arbitrary units - adjust to match your arm)
const float L1 = 10.0;  // Base to shoulder
const float L2 = 8.0;   // Shoulder to elbow
const float L3 = 6.0;   // Elbow to wrist
const float L4 = 4.0;   // Wrist to gripper

// Servo limits (adjust based on your arm's mechanical limits)
const int MIN_ANGLE = 60;   // Minimum servo angle
const int MAX_ANGLE = 120;  // Maximum servo angle
const int MID_ANGLE = 90;   // Center position
```

## 🎮 Usage Instructions

### Serial Monitor Commands
Open Arduino Serial Monitor (9600 baud) and use these commands:

| Command | Description |
|---------|-------------|
| `s` | **Sweep Mode**: Demonstrates basic servo movement |
| `i` | **IK Mode**: Automatic movement to predefined targets |
| `t` | **Target Mode**: Input custom target coordinates |
| `f` | **Forward Kinematics**: Show current end effector position |
| `r` | **Reset**: Return to home position |
| `h` | **Help**: Display command list |

### Demo Modes

#### 1. Sweep Mode (Default)
- Each joint sweeps through its range of motion
- Demonstrates basic servo functionality
- Good for testing hardware and calibrating servos

#### 2. IK Mode
- Automatically moves to 5 predefined target positions:
  - Forward and up: (15, 0, 10)
  - Right and up: (0, 15, 10)
  - Back and up: (-15, 0, 10)
  - Left and up: (0, -15, 10)
  - Straight up: (0, 0, 20)

#### 3. Target Mode
- Input custom X, Y, Z coordinates
- Watch the arm solve IK and move to target
- Real-time feedback on solution success/failure

## 🔬 Technical Details

### Inverse Kinematics Methods

#### 1. Analytical IK (Primary Method)
- **Purpose**: Fast, exact solutions for 3DOF positioning
- **Method**: Geometric relationships and trigonometry
- **Advantages**: Fast, precise, guaranteed solution if reachable
- **Limitations**: Only works for 3DOF positioning

**Mathematical Approach**:
```
1. Calculate distance from base to target
2. Use law of cosines for elbow angle
3. Use trigonometry for shoulder and base angles
4. Check reachability constraints
```

#### 2. Jacobian Transpose Method (Fallback)
- **Purpose**: Iterative solution for complex cases
- **Method**: Uses Jacobian matrix to map position errors to joint changes
- **Advantages**: Works for any DOF, fast convergence
- **Limitations**: May oscillate, requires good initial guess

**Update Rule**:
```
Δθ = α × J^T × (target - current_position)
```

#### 3. Numerical Optimization (Final Fallback)
- **Purpose**: Robust solution when other methods fail
- **Method**: Random search optimization
- **Advantages**: Always finds some solution
- **Limitations**: Slower, may not be optimal

### Forward Kinematics
The code implements a simplified 3DOF forward kinematics model:

```cpp
// Position calculation
float r = L2 * cos(theta2) + L3 * cos(theta2 + theta3);
x = r * cos(theta1);
y = r * sin(theta1);
z = L1 + L2 * sin(theta2) + L3 * sin(theta2 + theta3);
```

Where:
- `theta1`: Base rotation angle
- `theta2`: Shoulder pitch angle
- `theta3`: Elbow pitch angle
- `L1, L2, L3`: Link lengths

## 🛠️ Troubleshooting

### Common Issues

#### 1. Servos Not Moving
- Check power supply connections
- Verify servo signal wire connections
- Ensure Arduino is properly powered
- Check Serial Monitor for error messages

#### 2. Erratic Movement
- Reduce `SERVO_DELAY` for smoother motion
- Check for mechanical binding
- Verify servo angle limits are appropriate
- Ensure stable power supply

#### 3. IK Solutions Failing
- Check if target is within arm's reach
- Adjust `IK_TOLERANCE` for more/less precise solutions
- Increase `MAX_IK_ITERATIONS` for better convergence
- Verify link length constants match your arm

#### 4. Serial Communication Issues
- Ensure baud rate is set to 9600
- Check USB connection
- Restart Arduino IDE if needed
- Verify correct COM port selection

### Performance Optimization

#### 1. Faster IK Solutions
```cpp
// Reduce tolerance for faster solutions
const float IK_TOLERANCE = 0.5;  // Less precise but faster

// Increase learning rate for Jacobian method
const float LEARNING_RATE = 0.2;  // Faster convergence
```

#### 2. Smoother Motion
```cpp
// Reduce delay between servo updates
const int SERVO_DELAY = 10;  // Smoother motion

// Increase hold time for demonstrations
const int SERVO_HOLD_TIME = 1000;  // Longer pauses
```

## 🔧 Customization

### Adding New IK Methods
To implement additional IK algorithms:

1. Add new function declaration
2. Implement the algorithm
3. Add to `solveInverseKinematics()` function
4. Update help text

### Extending to Full 6DOF
For complete 6DOF control:

1. Implement full DH parameter forward kinematics
2. Add wrist orientation control
3. Extend Jacobian matrix to 6x6
4. Add orientation constraints

### Adding Trajectory Planning
For smooth path following:

1. Implement cubic spline interpolation
2. Add velocity and acceleration limits
3. Create waypoint-based motion
4. Add collision detection

## 📚 Educational Value

This code demonstrates key robotics concepts:

- **Forward vs. Inverse Kinematics**: Understanding the relationship between joint angles and end-effector position
- **Multiple Solution Methods**: Learning when to use different algorithms
- **Real-time Control**: Implementing feedback control for robotic systems
- **Hardware Integration**: Connecting mathematical algorithms to physical hardware
- **Error Handling**: Managing cases where solutions don't exist

## 🚨 Safety Considerations

1. **Power Off**: Always power off before making connections
2. **Mechanical Safety**: Ensure arm is securely mounted
3. **Power Limits**: Don't exceed servo specifications
4. **Emergency Stop**: Have a way to quickly power off the system
5. **Clear Workspace**: Keep area around arm clear during operation
6. **Supervision**: Don't leave arm running unattended

## 📖 Further Reading

- **Robotics Fundamentals**: Craig, J.J. "Introduction to Robotics"
- **Inverse Kinematics**: Spong, M.W. "Robot Modeling and Control"
- **Arduino Robotics**: McRoberts, M. "Beginning Arduino"
- **Mathematical Background**: Linear algebra, trigonometry, optimization

## 🤝 Contributing

Feel free to improve this code by:
- Adding new IK algorithms
- Improving error handling
- Adding more demo modes
- Optimizing performance
- Adding safety features

## 📄 License

This code is provided as-is for educational purposes. Use at your own risk and ensure proper safety measures when working with robotic systems.

---

**Happy Robotics! 🤖✨**
