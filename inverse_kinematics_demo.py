import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from scipy.optimize import minimize
import math

class RobotArm:
    def __init__(self, link_lengths):
        """
        Initialize a 2D robot arm with given link lengths
        
        INVERSE KINEMATICS OVERVIEW:
        Inverse kinematics (IK) is the process of finding joint angles that position
        the end-effector at a desired location. This is the opposite of forward
        kinematics, which calculates end-effector position from joint angles.
        
        The IK problem is typically more complex because:
        1. Multiple solutions may exist (redundancy)
        2. Some targets may be unreachable
        3. Solutions may require complex optimization
        
        Args:
            link_lengths: List of link lengths [l1, l2, l3, ...]
        """
        self.link_lengths = np.array(link_lengths)
        self.num_joints = len(link_lengths)
        self.joint_angles = np.zeros(self.num_joints)
        
    def forward_kinematics(self, angles):
        """
        Calculate end-effector position given joint angles
        
        FORWARD KINEMATICS EXPLANATION:
        Forward kinematics is the "easy" direction - given joint angles,
        we can directly calculate where the end-effector ends up.
        
        For a 2D robot arm:
        - Each joint rotates around the Z-axis (perpendicular to the plane)
        - Each link extends in the X-Y plane
        - The position of each joint depends on ALL previous joint angles
        - We use trigonometry: x = length * cos(angle), y = length * sin(angle)
        
        Mathematical formula:
        x = Σ(l_i * cos(Σθ_j)) for i from 1 to n, j from 1 to i
        y = Σ(l_i * sin(Σθ_j)) for i from 1 to n, j from 1 to i
        
        Where:
        - l_i = length of link i
        - θ_j = angle of joint j
        - The inner sum Σθ_j represents cumulative rotation up to joint i
        
        Args:
            angles: Array of joint angles in radians
            
        Returns:
            end_effector_pos: [x, y] position of end effector
            joint_positions: List of [x, y] positions for each joint
        """
        joint_positions = []
        x, y = 0, 0
        
        for i in range(self.num_joints):
            joint_positions.append([x, y])
            
            # Calculate next joint position
            # The cumulative angle is the sum of all previous joint angles
            cumulative_angle = np.sum(angles[:i+1])
            x += self.link_lengths[i] * np.cos(cumulative_angle)
            y += self.link_lengths[i] * np.sin(cumulative_angle)
            
        joint_positions.append([x, y])  # End effector position
        return np.array([x, y]), joint_positions
    
    def analytical_ik_2dof(self, target_pos):
        """
        Analytical inverse kinematics for 2-DOF robot arm
        
        ANALYTICAL IK EXPLANATION:
        For 2-DOF arms, we can solve IK analytically using geometric relationships.
        This method is:
        - Fast and precise
        - Guaranteed to find the best solution
        - Limited to 2-DOF arms only
        
        The solution involves:
        1. Using the law of cosines to find the elbow angle (θ2)
        2. Using trigonometry to find the base angle (θ1)
        3. Checking both elbow-up and elbow-down configurations
        
        Mathematical approach:
        - Let d = distance from base to target
        - Use law of cosines: d² = l1² + l2² - 2*l1*l2*cos(π-θ2)
        - Solve for θ2: cos(θ2) = (d² - l1² - l2²) / (2*l1*l2)
        - Find θ1 using: θ1 = atan2(y, x) - atan2(l2*sin(θ2), l1 + l2*cos(θ2))
        
        Args:
            target_pos: [x, y] target position
            
        Returns:
            angles: [theta1, theta2] joint angles (if solution exists)
        """
        if len(self.link_lengths) != 2:
            raise ValueError("Analytical IK only works for 2-DOF arms")
            
        x, y = target_pos
        l1, l2 = self.link_lengths
        
        # Distance from base to target
        d = np.sqrt(x**2 + y**2)
        
        # Check if target is reachable
        # Target must be within the arm's reach (l1 + l2) and not too close (|l1 - l2|)
        if d > l1 + l2 or d < abs(l1 - l2):
            return None
            
        # Calculate theta2 (elbow angle) using law of cosines
        # cos(θ2) = (d² - l1² - l2²) / (2*l1*l2)
        cos_theta2 = (d**2 - l1**2 - l2**2) / (2 * l1 * l2)
        cos_theta2 = np.clip(cos_theta2, -1, 1)  # Ensure valid range for arccos
        theta2 = np.arccos(cos_theta2)
        
        # Two possible solutions (elbow up/down configurations)
        # This gives us redundancy - multiple ways to reach the same target
        theta2_solutions = [theta2, -theta2]
        
        best_solution = None
        min_error = float('inf')
        
        for theta2 in theta2_solutions:
            # Calculate theta1 (base angle)
            # Use the relationship: θ1 = atan2(y, x) - atan2(k2, k1)
            # where k1 = l1 + l2*cos(θ2) and k2 = l2*sin(θ2)
            k1 = l1 + l2 * np.cos(theta2)
            k2 = l2 * np.sin(theta2)
            
            theta1 = np.arctan2(y, x) - np.arctan2(k2, k1)
            
            # Check solution by calculating actual end position
            angles = [theta1, theta2]
            end_pos, _ = self.forward_kinematics(angles)
            error = np.linalg.norm(end_pos - target_pos)
            
            if error < min_error:
                min_error = error
                best_solution = angles
                
        return best_solution
    
    def numerical_ik(self, target_pos, initial_angles=None):
        """
        Numerical inverse kinematics using optimization
        
        NUMERICAL IK EXPLANATION:
        For arms with more than 2 degrees of freedom, analytical solutions
        become very complex or impossible. Numerical methods use optimization
        to find solutions by:
        1. Starting with an initial guess
        2. Iteratively improving the solution
        3. Minimizing the distance between current and target positions
        
        This method:
        - Works for any number of degrees of freedom
        - May get stuck in local minima
        - Requires more computational time
        - Uses scipy's L-BFGS-B optimizer (Limited-memory BFGS with Box constraints)
        
        The optimization problem is:
        Minimize: ||f(θ) - target||
        Subject to: -π ≤ θ_i ≤ π for all joints i
        
        Where f(θ) is the forward kinematics function.
        
        Args:
            target_pos: [x, y] target position
            initial_angles: Initial guess for joint angles
            
        Returns:
            angles: Optimized joint angles
        """
        if initial_angles is None:
            initial_angles = self.joint_angles.copy()
            
        def objective(angles):
            """Objective function: minimize distance to target"""
            end_pos, _ = self.forward_kinematics(angles)
            return np.linalg.norm(end_pos - target_pos)
        
        # Add joint limit constraints (each joint can rotate from -π to π)
        bounds = [(-np.pi, np.pi) for _ in range(self.num_joints)]
        
        # Use L-BFGS-B optimizer (Limited-memory BFGS with Box constraints)
        # This is efficient for problems with bounds and doesn't require gradients
        result = minimize(objective, initial_angles, bounds=bounds, 
                         method='L-BFGS-B')
        
        return result.x
    
    def jacobian(self, angles):
        """
        Calculate the Jacobian matrix for the robot arm
        
        JACOBIAN MATRIX EXPLANATION:
        The Jacobian matrix relates joint velocities to end-effector velocities.
        It's a fundamental concept in robotics that tells us how small changes
        in joint angles affect the end-effector position.
        
        Mathematical definition:
        J = [∂x/∂θ₁  ∂x/∂θ₂  ...  ∂x/∂θₙ]
            [∂y/∂θ₁  ∂y/∂θ₂  ...  ∂y/∂θₙ]
        
        Where:
        - ∂x/∂θᵢ = partial derivative of x position with respect to joint i
        - ∂y/∂θᵢ = partial derivative of y position with respect to joint i
        
        Physical interpretation:
        - J[i,j] tells us how much joint j affects the velocity of end-effector in direction i
        - Large values mean small joint changes cause large end-effector movement
        - Small values mean the joint has little effect on that direction
        
        The Jacobian is crucial for:
        - Inverse kinematics using Jacobian transpose method
        - Velocity control
        - Singularity analysis
        - Workspace analysis
        
        Args:
            angles: Current joint angles
            
        Returns:
            J: Jacobian matrix of shape (2, num_joints)
        """
        J = np.zeros((2, self.num_joints))
        
        # Calculate end effector position
        end_pos, joint_positions = self.forward_kinematics(angles)
        
        for i in range(self.num_joints):
            # Calculate partial derivatives
            dx_dtheta = 0
            dy_dtheta = 0
            
            # The partial derivative for joint i affects all subsequent links
            for j in range(i, self.num_joints):
                angle_sum = np.sum(angles[:j+1])
                # ∂x/∂θᵢ = -Σ(lⱼ * sin(Σθₖ)) for j ≥ i
                dx_dtheta += -self.link_lengths[j] * np.sin(angle_sum)
                # ∂y/∂θᵢ = Σ(lⱼ * cos(Σθₖ)) for j ≥ i
                dy_dtheta += self.link_lengths[j] * np.cos(angle_sum)
                
            J[0, i] = dx_dtheta  # ∂x/∂θᵢ
            J[1, i] = dy_dtheta  # ∂y/∂θᵢ
            
        return J
    
    def ik_jacobian_transpose(self, target_pos, max_iterations=50, tolerance=1e-3):
        """
        Inverse kinematics using Jacobian transpose method
        
        JACOBIAN TRANSPOSE METHOD EXPLANATION:
        This is an iterative method that uses the Jacobian matrix to solve IK.
        It's based on the principle that:
        
        Δθ = α * J^T * (target - current_position)
        
        Where:
        - Δθ = change in joint angles
        - α = learning rate (step size)
        - J^T = transpose of the Jacobian matrix
        - (target - current_position) = position error
        
        How it works:
        1. Calculate current end-effector position
        2. Compute position error
        3. Use J^T to map position error to joint angle changes
        4. Update joint angles
        5. Repeat until convergence
        
        Advantages:
        - Fast convergence for well-conditioned problems
        - No need for matrix inversion
        - Works well for redundant manipulators
        
        Disadvantages:
        - May oscillate if learning rate is too high
        - Can get stuck in local minima
        - Performance depends on Jacobian conditioning
        
        Args:
            target_pos: [x, y] target position
            max_iterations: Maximum number of iterations
            tolerance: Convergence tolerance
            
        Returns:
            angles: Final joint angles
        """
        angles = self.joint_angles.copy()
        
        for iteration in range(max_iterations):
            # Calculate current end-effector position
            end_pos, _ = self.forward_kinematics(angles)
            
            # Calculate position error
            error = target_pos - end_pos
            
            # Check if we've converged
            if np.linalg.norm(error) < tolerance:
                break
                
            # Calculate Jacobian matrix
            J = self.jacobian(angles)
            
            # Use Jacobian transpose to update angles
            # J^T maps position errors to joint angle changes
            J_transpose = J.T
            
            # Update rule: Δθ = α * J^T * error
            # The learning rate α controls step size
            angle_update = J_transpose @ error
            angles += 0.1 * angle_update  # Learning rate = 0.1
            
        return angles

class InverseKinematicsDemo:
    def __init__(self):
        """
        Demo class for showcasing different inverse kinematics methods
        
        This demo demonstrates:
        1. Workspace visualization - showing reachable areas
        2. IK method comparison - numerical vs Jacobian
        3. Animated movement - watching the arm move to targets
        """
        # Create a 3-DOF robot arm with link lengths [2.0, 1.5, 1.0]
        # This gives us a good balance of reach and dexterity
        self.robot = RobotArm([2.0, 1.5, 1.0])
        self.target_pos = np.array([2.0, 2.0])
        self.animation_speed = 0.02
        
    def plot_workspace(self):
        """
        Plot the robot arm workspace
        
        WORKSPACE EXPLANATION:
        The workspace is the set of all points that the end-effector can reach.
        For a 3-DOF arm, the workspace is typically a ring-shaped region.
        
        We generate the workspace by:
        1. Sampling joint angles across their full range
        2. Calculating end-effector positions for each combination
        3. Plotting all reachable points
        
        The workspace shape depends on:
        - Link lengths
        - Joint angle limits
        - Number of degrees of freedom
        
        This visualization helps understand:
        - Where the robot can reach
        - Where IK solutions exist
        - Optimal arm configurations
        """
        fig, ax = plt.subplots(figsize=(10, 8))
        
        print("Generating workspace... This may take a moment...")
        
        # Generate workspace points by sampling joint angles
        # We use 50 points per joint for reasonable resolution
        theta1_range = np.linspace(-np.pi, np.pi, 50)
        theta2_range = np.linspace(-np.pi, np.pi, 50)
        theta3_range = np.linspace(-np.pi, np.pi, 50)
        
        workspace_points = []
        
        # Sample all combinations of joint angles
        for theta1 in theta1_range:
            for theta2 in theta2_range:
                for theta3 in theta3_range:
                    angles = [theta1, theta2, theta3]
                    end_pos, _ = self.robot.forward_kinematics(angles)
                    workspace_points.append(end_pos)
        
        workspace_points = np.array(workspace_points)
        
        # Plot workspace as a scatter plot
        # Alpha=0.1 makes points semi-transparent to show density
        ax.scatter(workspace_points[:, 0], workspace_points[:, 1], 
                  alpha=0.1, s=1, color='lightblue', label='Workspace')
        
        # Plot current robot arm configuration
        end_pos, joint_positions = self.robot.forward_kinematics(self.robot.joint_angles)
        joint_positions = np.array(joint_positions)
        
        ax.plot(joint_positions[:, 0], joint_positions[:, 1], 'b-o', 
                linewidth=2, markersize=8, label='Robot Arm')
        
        # Plot target position
        ax.plot(self.target_pos[0], self.target_pos[1], 'r*', 
                markersize=15, label='Target')
        
        ax.set_xlabel('X Position')
        ax.set_ylabel('Y Position')
        ax.set_title('Robot Arm Workspace and Current Configuration\n' +
                    'Blue dots show all reachable positions')
        ax.legend()
        ax.grid(True, alpha=0.3)
        ax.set_aspect('equal')
        
        plt.tight_layout()
        plt.show()
    
    def animate_movement(self, target_pos, method='numerical'):
        """
        Animate the robot arm moving to a target position
        
        ANIMATION EXPLANATION:
        This function shows the robot arm solving an IK problem in real-time.
        It demonstrates how different IK methods work by showing:
        1. Initial arm configuration
        2. Target position
        3. Final arm configuration after IK solution
        
        The animation helps visualize:
        - How the arm moves to reach the target
        - The quality of IK solutions
        - Differences between IK methods
        - Joint angle changes required
        
        Args:
            target_pos: Target position [x, y]
            method: IK method to use ('numerical', 'jacobian', or 'analytical')
        """
        fig, ax = plt.subplots(figsize=(10, 8))
        
        # Set up the plot
        ax.set_xlim(-4, 4)
        ax.set_ylim(-4, 4)
        ax.set_xlabel('X Position')
        ax.set_ylabel('Y Position')
        ax.set_title(f'Robot Arm IK Animation ({method} method)\n' +
                    'Watch the arm move to the target position')
        ax.grid(True, alpha=0.3)
        ax.set_aspect('equal')
        
        # Get initial robot arm configuration
        end_pos, joint_positions = self.robot.forward_kinematics(self.robot.joint_angles)
        joint_positions = np.array(joint_positions)
        
        # Plot elements
        arm_line, = ax.plot(joint_positions[:, 0], joint_positions[:, 1], 'b-o', 
                           linewidth=2, markersize=8, label='Robot Arm')
        target_point, = ax.plot(target_pos[0], target_pos[1], 'r*', 
                               markersize=15, label='Target')
        end_point, = ax.plot(end_pos[0], end_pos[1], 'go', 
                            markersize=10, label='End Effector')
        
        ax.legend()
        
        def animate(frame):
            """Animation function called for each frame"""
            # Calculate IK solution using specified method
            if method == 'analytical' and len(self.robot.link_lengths) == 2:
                # Analytical method only works for 2-DOF arms
                solution = self.robot.analytical_ik_2dof(target_pos)
                if solution is not None:
                    self.robot.joint_angles = solution
            elif method == 'jacobian':
                # Use Jacobian transpose method
                self.robot.joint_angles = self.robot.ik_jacobian_transpose(target_pos)
            else:
                # Use numerical optimization method
                self.robot.joint_angles = self.robot.numerical_ik(target_pos)
            
            # Update robot arm visualization
            end_pos, joint_positions = self.robot.forward_kinematics(self.robot.joint_angles)
            joint_positions = np.array(joint_positions)
            
            arm_line.set_data(joint_positions[:, 0], joint_positions[:, 1])
            end_point.set_data(end_pos[0], end_pos[1])
            
            return arm_line, end_point
        
        # Create animation with 1 frame (instant movement)
        # interval=1000 means 1 second delay to show the result
        anim = FuncAnimation(fig, animate, frames=1, interval=1000, 
                           repeat=False, blit=True)
        plt.tight_layout()
        plt.show()
    
    def compare_methods(self, target_pos):
        """
        Compare different IK methods side by side
        
        METHOD COMPARISON EXPLANATION:
        This function demonstrates the differences between IK methods by:
        1. Running the same target through different algorithms
        2. Showing final arm configurations
        3. Displaying solution quality (error)
        4. Highlighting method-specific characteristics
        
        Key differences to observe:
        - Numerical IK: Often finds the most direct path
        - Jacobian IK: May show more natural arm movements
        - Solution quality: Error values indicate accuracy
        - Computation time: Some methods are faster than others
        
        Args:
            target_pos: Target position to test
            
        Returns:
            results: Dictionary with results from each method
        """
        methods = ['numerical', 'jacobian']
        results = {}
        
        fig, axes = plt.subplots(1, len(methods), figsize=(15, 6))
        if len(methods) == 1:
            axes = [axes]
        
        for i, method in enumerate(methods):
            ax = axes[i]
            
            # Reset robot to initial configuration for fair comparison
            self.robot.joint_angles = np.zeros(self.robot.num_joints)
            
            # Calculate IK using current method
            if method == 'jacobian':
                angles = self.robot.ik_jacobian_transpose(target_pos)
            else:
                angles = self.robot.numerical_ik(target_pos)
            
            # Get final arm configuration
            end_pos, joint_positions = self.robot.forward_kinematics(angles)
            joint_positions = np.array(joint_positions)
            
            # Plot result
            ax.plot(joint_positions[:, 0], joint_positions[:, 1], 'b-o', 
                   linewidth=2, markersize=8, label='Robot Arm')
            ax.plot(target_pos[0], target_pos[1], 'r*', 
                   markersize=15, label='Target')
            ax.plot(end_pos[0], end_pos[1], 'go', 
                   markersize=10, label='End Effector')
            
            ax.set_xlabel('X Position')
            ax.set_ylabel('Y Position')
            ax.set_title(f'{method.capitalize()} IK Method\n' +
                        'Compare arm configurations and errors')
            ax.legend()
            ax.grid(True, alpha=0.3)
            ax.set_aspect('equal')
            
            # Calculate and display error
            error = np.linalg.norm(end_pos - target_pos)
            ax.text(0.05, 0.95, f'Error: {error:.4f}', transform=ax.transAxes, 
                   verticalalignment='top', bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.5))
            
            # Store results for comparison
            results[method] = {'angles': angles, 'error': error, 'end_pos': end_pos}
        
        plt.tight_layout()
        plt.show()
        
        return results

def main():
    """
    Main demonstration function
    
    This function showcases the complete inverse kinematics workflow:
    1. Workspace analysis - understanding reachable areas
    2. Target reaching - solving specific IK problems
    3. Method comparison - evaluating different algorithms
    4. Results analysis - interpreting solution quality
    """
    print("Inverse Kinematics Robot Arm Demo")
    print("=" * 40)
    print()
    print("WHAT IS INVERSE KINEMATICS?")
    print("Inverse kinematics (IK) solves the problem: 'Given a desired")
    print("end-effector position, what joint angles should I use?'")
    print()
    print("This is the opposite of forward kinematics, which answers:")
    print("'Given joint angles, where does the end-effector end up?'")
    print()
    print("WHY IS IK IMPORTANT?")
    print("- Robot control: Move end-effector to specific locations")
    print("- Path planning: Follow desired trajectories")
    print("- Human-robot interaction: Reach for objects")
    print("- Manufacturing: Position tools accurately")
    print()
    
    # Create demo instance
    demo = InverseKinematicsDemo()
    
    # Example 1: Show workspace
    print("1. PLOTTING ROBOT ARM WORKSPACE")
    print("   This shows all positions the robot can reach.")
    print("   The workspace shape depends on link lengths and joint limits.")
    print()
    demo.plot_workspace()
    
    # Example 2: Animate movement to target
    target = np.array([2.5, 1.5])
    print(f"2. ANIMATING MOVEMENT TO TARGET {target}")
    print("   Watch the robot arm solve the IK problem and move to the target.")
    print("   This demonstrates how IK algorithms work in real-time.")
    print()
    demo.animate_movement(target, method='numerical')
    
    # Example 3: Compare different IK methods
    print(f"3. COMPARING IK METHODS FOR TARGET {target}")
    print("   Different IK algorithms may find different solutions.")
    print("   Compare arm configurations, errors, and computation time.")
    print()
    results = demo.compare_methods(target)
    
    # Print detailed results
    print("RESULTS ANALYSIS:")
    print("=" * 40)
    for method, result in results.items():
        print(f"\n{method.upper()} IK METHOD:")
        print(f"  Final joint angles: {result['angles']}")
        print(f"  Position error: {result['error']:.6f}")
        print(f"  End position: {result['end_pos']}")
        
        # Interpret results
        if result['error'] < 0.01:
            print("  ✓ Excellent solution - very low error")
        elif result['error'] < 0.1:
            print("  ✓ Good solution - acceptable error")
        elif result['error'] < 0.5:
            print("  ⚠ Fair solution - moderate error")
        else:
            print("  ✗ Poor solution - high error")
    
    print("\n" + "=" * 40)
    print("DEMO COMPLETED!")
    print()
    print("KEY TAKEAWAYS:")
    print("- IK is essential for robot control and automation")
    print("- Multiple methods exist, each with trade-offs")
    print("- Workspace analysis helps understand robot capabilities")
    print("- Error metrics indicate solution quality")
    print()
    print("Try running the interactive demo for hands-on experience!")

if __name__ == "__main__":
    main() 