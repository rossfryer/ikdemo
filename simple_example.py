#!/usr/bin/env python3
"""
Simple example demonstrating inverse kinematics for a robot arm
"""

import numpy as np
from inverse_kinematics_demo import RobotArm

def main():
    """Simple example of inverse kinematics"""
    print("Simple Inverse Kinematics Example")
    print("=" * 40)
    
    # Create a 3-DOF robot arm
    print("Creating a 3-DOF robot arm with link lengths [2.0, 1.5, 1.0]")
    robot = RobotArm([2.0, 1.5, 1.0])
    
    # Define target positions
    targets = [
        [3.0, 1.0],
        [2.0, 2.0],
        [1.0, 1.5],
        [0.5, 0.5]
    ]
    
    print(f"\nRobot arm has {robot.num_joints} joints")
    print(f"Link lengths: {robot.link_lengths}")
    
    # Test each target
    for i, target in enumerate(targets):
        print(f"\n--- Target {i+1}: {target} ---")
        
        # Solve IK using numerical method
        angles = robot.numerical_ik(target)
        
        # Calculate end position
        end_pos, joint_positions = robot.forward_kinematics(angles)
        
        # Calculate error
        error = np.linalg.norm(end_pos - target)
        
        print(f"Target position: {target}")
        print(f"Joint angles: {angles}")
        print(f"End position: {end_pos}")
        print(f"Error: {error:.6f}")
        
        # Check if target is reachable
        if error < 0.1:
            print("✓ Target reached successfully!")
        else:
            print("✗ Target may be outside workspace or IK failed to converge")
    
    print("\n" + "=" * 40)
    print("Example completed!")

if __name__ == "__main__":
    main() 