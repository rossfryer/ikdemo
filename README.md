# Inverse Kinematics Robot Arm Demo

A Python simulation demonstrating inverse kinematics for a 2D robot arm with multiple degrees of freedom. This project includes both analytical and numerical methods for solving inverse kinematics problems.

## Features

- **2D Robot Arm Simulation**: Visualize a multi-joint robot arm in 2D space
- **Multiple IK Methods**: 
  - Analytical IK (for 2-DOF arms)
  - Numerical IK using optimization
  - Jacobian transpose method
- **Interactive Demo**: Click to set target positions and see real-time IK solutions
- **Workspace Visualization**: See the reachable workspace of the robot arm
- **Method Comparison**: Compare different IK algorithms side by side
- **Real-time Animation**: Watch the robot arm move to target positions

## Installation

1. Clone or download this repository
2. Install the required dependencies:

```bash
pip install -r requirements.txt
```

## Usage

### Main Demo (`inverse_kinematics_demo.py`)

Run the comprehensive demo that shows:
- Robot arm workspace
- Animated movement to targets
- Comparison of different IK methods

```bash
python inverse_kinematics_demo.py
```

### Interactive Demo (`interactive_demo.py`)

Run the interactive demo where you can:
- Click anywhere to set target positions
- Switch between IK methods using keyboard shortcuts
- See real-time IK solutions

```bash
python interactive_demo.py
```

**Interactive Demo Controls:**
- **Mouse Click**: Set target position
- **'n' key**: Switch to Numerical IK method
- **'j' key**: Switch to Jacobian IK method
- **Close window**: Exit the demo

## Robot Arm Configuration

The default robot arm has 3 degrees of freedom with link lengths:
- Link 1: 2.0 units
- Link 2: 1.5 units  
- Link 3: 1.0 units

You can modify the link lengths in the code to experiment with different arm configurations.

## IK Methods Explained

### 1. Analytical IK (2-DOF only)
- Uses geometric relationships to find exact solutions
- Fast and precise for 2-DOF arms
- May have multiple solutions (elbow up/down configurations)

### 2. Numerical IK
- Uses optimization to minimize distance to target
- Works for any number of degrees of freedom
- May get stuck in local minima
- Uses scipy's L-BFGS-B optimizer

### 3. Jacobian Transpose Method
- Iterative method using the Jacobian matrix
- Computes how joint velocities affect end-effector velocity
- Uses gradient descent approach
- Generally faster than numerical optimization

## Mathematical Background

### Forward Kinematics
The end-effector position is calculated as:
```
x = Σ(l_i * cos(Σθ_j))
y = Σ(l_i * sin(Σθ_j))
```
where `l_i` are link lengths and `θ_j` are joint angles.

### Jacobian Matrix
The Jacobian relates joint velocities to end-effector velocities:
```
J = [∂x/∂θ₁  ∂x/∂θ₂  ...  ∂x/∂θₙ]
    [∂y/∂θ₁  ∂y/∂θ₂  ...  ∂y/∂θₙ]
```

### Inverse Kinematics
The goal is to find joint angles θ that minimize:
```
||f(θ) - target||
```
where `f(θ)` is the forward kinematics function.

## Examples

### Basic Usage
```python
from inverse_kinematics_demo import RobotArm

# Create a 3-DOF robot arm
robot = RobotArm([2.0, 1.5, 1.0])

# Set target position
target = [2.5, 1.5]

# Solve IK using numerical method
angles = robot.numerical_ik(target)

# Get end-effector position
end_pos, joint_positions = robot.forward_kinematics(angles)
print(f"Target: {target}")
print(f"End position: {end_pos}")
print(f"Joint angles: {angles}")
```

### Interactive Demo
```python
from interactive_demo import InteractiveIKDemo

# Run interactive demo
demo = InteractiveIKDemo()
demo.run()
```

## Customization

### Changing Robot Configuration
Modify the link lengths in the demo classes:
```python
# For a 2-DOF arm
robot = RobotArm([2.0, 1.5])

# For a 4-DOF arm
robot = RobotArm([1.5, 1.2, 1.0, 0.8])
```

### Adjusting IK Parameters
```python
# Numerical IK with custom bounds
bounds = [(-np.pi/2, np.pi/2) for _ in range(robot.num_joints)]

# Jacobian IK with custom parameters
angles = robot.ik_jacobian_transpose(target, max_iterations=200, tolerance=1e-4)
```

## Troubleshooting

### Common Issues

1. **Target not reachable**: The target position is outside the robot's workspace
2. **Poor convergence**: Try different initial angles or IK methods
3. **Multiple solutions**: Analytical IK may find multiple valid configurations

### Performance Tips

- Use Jacobian method for real-time applications
- Use numerical method for precise positioning
- Reduce workspace sampling for faster workspace visualization

## Dependencies

- **numpy**: Numerical computations
- **matplotlib**: Visualization and animation
- **scipy**: Optimization algorithms

## License

This project is open source and available under the MIT License.

## Contributing

Feel free to contribute by:
- Adding new IK algorithms
- Improving visualization
- Adding 3D support
- Optimizing performance
- Adding more robot configurations 