#!/usr/bin/env python3
"""
Simple test script for the inverse kinematics demo
"""

import numpy as np
from inverse_kinematics_demo import RobotArm

def test_forward_kinematics():
    """Test forward kinematics"""
    print("Testing Forward Kinematics...")
    
    # Create a simple 2-DOF arm
    robot = RobotArm([1.0, 1.0])
    
    # Test with zero angles
    angles = [0, 0]
    end_pos, joint_positions = robot.forward_kinematics(angles)
    expected = [2.0, 0.0]  # Should be at (2, 0) for zero angles
    
    print(f"Zero angles: {angles}")
    print(f"End position: {end_pos}")
    print(f"Expected: {expected}")
    print(f"Error: {np.linalg.norm(end_pos - expected)}")
    print()

def test_analytical_ik():
    """Test analytical IK for 2-DOF arm"""
    print("Testing Analytical IK...")
    
    robot = RobotArm([1.0, 1.0])
    target = [1.5, 0.5]
    
    solution = robot.analytical_ik_2dof(target)
    
    if solution is not None:
        end_pos, _ = robot.forward_kinematics(solution)
        error = np.linalg.norm(end_pos - target)
        
        print(f"Target: {target}")
        print(f"Solution angles: {solution}")
        print(f"End position: {end_pos}")
        print(f"Error: {error}")
    else:
        print(f"Target {target} not reachable")
    print()

def test_numerical_ik():
    """Test numerical IK"""
    print("Testing Numerical IK...")
    
    robot = RobotArm([1.0, 1.0, 0.5])
    target = [2.0, 1.0]
    
    solution = robot.numerical_ik(target)
    end_pos, _ = robot.forward_kinematics(solution)
    error = np.linalg.norm(end_pos - target)
    
    print(f"Target: {target}")
    print(f"Solution angles: {solution}")
    print(f"End position: {end_pos}")
    print(f"Error: {error}")
    print()

def test_jacobian_ik():
    """Test Jacobian IK"""
    print("Testing Jacobian IK...")
    
    robot = RobotArm([1.0, 1.0, 0.5])
    target = [1.8, 0.8]
    
    solution = robot.ik_jacobian_transpose(target)
    end_pos, _ = robot.forward_kinematics(solution)
    error = np.linalg.norm(end_pos - target)
    
    print(f"Target: {target}")
    print(f"Solution angles: {solution}")
    print(f"End position: {end_pos}")
    print(f"Error: {error}")
    print()

def main():
    """Run all tests"""
    print("Inverse Kinematics Test Suite")
    print("=" * 40)
    
    test_forward_kinematics()
    test_analytical_ik()
    test_numerical_ik()
    test_jacobian_ik()
    
    print("All tests completed!")

if __name__ == "__main__":
    main() 