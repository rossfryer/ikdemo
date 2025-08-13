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
        This robot arm demonstrates inverse kinematics (IK) - the process of
        finding joint angles that position the end-effector at a desired location.
        
        The arm has multiple degrees of freedom (DOF), where each DOF represents
        a joint that can rotate independently. More DOFs provide greater flexibility
        but make IK problems more complex.
        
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
        This is the "easy" direction in robotics - given joint angles,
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

class InteractiveIKDemo:
    def __init__(self):
        """
        Interactive demo for exploring inverse kinematics
        
        This demo allows you to:
        1. Click anywhere to set target positions
        2. Switch between different IK methods
        3. See real-time IK solutions
        4. Understand how different algorithms work
        
        The robot arm has 3 degrees of freedom, providing good flexibility
        while keeping the IK problem manageable.
        """
        # Create a 3-DOF robot arm with link lengths [2.0, 1.5, 1.0]
        # This gives us a good balance of reach and dexterity
        self.robot = RobotArm([2.0, 1.5, 1.0])
        self.target_pos = np.array([2.0, 2.0])
        self.method = 'numerical'  # 'numerical' or 'jacobian'
        
        # Set up the plot
        self.fig, self.ax = plt.subplots(figsize=(12, 8))
        self.setup_plot()
        
        # Plot initial robot arm
        self.update_plot()
        
        # Connect click event
        self.fig.canvas.mpl_connect('button_press_event', self.on_click)
        
    def setup_plot(self):
        """Set up the initial plot with proper labels and title"""
        self.ax.set_xlim(-4, 4)
        self.ax.set_ylim(-4, 4)
        self.ax.set_xlabel('X Position')
        self.ax.set_ylabel('Y Position')
        self.ax.set_title('Interactive Robot Arm IK Demo\n' +
                         'Click anywhere to set target position and see IK solutions!')
        self.ax.grid(True, alpha=0.3)
        self.ax.set_aspect('equal')
        
    def update_plot(self):
        """Update the robot arm plot with current configuration"""
        self.ax.clear()
        self.ax.set_xlim(-4, 4)
        self.ax.set_ylim(-4, 4)
        self.ax.set_xlabel('X Position')
        self.ax.set_ylabel('Y Position')
        self.ax.set_title('Interactive Robot Arm IK Demo\n' +
                         'Click anywhere to set target position and see IK solutions!')
        self.ax.grid(True, alpha=0.3)
        self.ax.set_aspect('equal')
        
        # Plot robot arm
        end_pos, joint_positions = self.robot.forward_kinematics(self.robot.joint_angles)
        joint_positions = np.array(joint_positions)
        
        self.ax.plot(joint_positions[:, 0], joint_positions[:, 1], 'b-o', 
                    linewidth=2, markersize=8, label='Robot Arm')
        
        # Plot target
        self.ax.plot(self.target_pos[0], self.target_pos[1], 'r*', 
                    markersize=15, label='Target')
        
        # Plot end effector
        self.ax.plot(end_pos[0], end_pos[1], 'go', 
                    markersize=10, label='End Effector')
        
        # Calculate and display error
        error = np.linalg.norm(end_pos - self.target_pos)
        self.ax.text(0.05, 0.95, f'Position Error: {error:.4f}', transform=self.ax.transAxes, 
                    verticalalignment='top', bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.5))
        
        # Display current method
        self.ax.text(0.05, 0.85, f'IK Method: {self.method.capitalize()}', transform=self.ax.transAxes, 
                    verticalalignment='top', bbox=dict(boxstyle='round', facecolor='lightblue', alpha=0.5))
        
        # Display joint angles
        angle_text = f'Joint Angles:\nθ₁: {self.robot.joint_angles[0]:.3f}\nθ₂: {self.robot.joint_angles[1]:.3f}\nθ₃: {self.robot.joint_angles[2]:.3f}'
        self.ax.text(0.05, 0.65, angle_text, transform=self.ax.transAxes, 
                    verticalalignment='top', bbox=dict(boxstyle='round', facecolor='lightgreen', alpha=0.5))
        
        # Display instructions
        instructions = ('Controls:\n' +
                      '• Click to set target\n' +
                      '• Press "n" for Numerical IK\n' +
                      '• Press "j" for Jacobian IK\n' +
                      '• Close window to exit')
        self.ax.text(0.05, 0.05, instructions, transform=self.ax.transAxes, 
                    verticalalignment='bottom', bbox=dict(boxstyle='round', facecolor='lightcoral', alpha=0.5))
        
        # Display IK method explanations
        if self.method == 'numerical':
            method_info = ('Numerical IK:\n' +
                          '• Uses optimization\n' +
                          '• Works for any DOF\n' +
                          '• May find local minima\n' +
                          '• Generally accurate')
        else:
            method_info = ('Jacobian IK:\n' +
                          '• Uses Jacobian matrix\n' +
                          '• Iterative approach\n' +
                          '• Fast convergence\n' +
                          '• May oscillate')
        
        self.ax.text(0.75, 0.95, method_info, transform=self.ax.transAxes, 
                    verticalalignment='top', bbox=dict(boxstyle='round', facecolor='lightyellow', alpha=0.5))
        
        self.ax.legend()
        self.fig.canvas.draw()
        
    def on_click(self, event):
        """Handle mouse click events to set new target positions"""
        if event.inaxes != self.ax:
            return
            
        # Set new target position
        self.target_pos = np.array([event.xdata, event.ydata])
        
        print(f"\n🎯 New target set at: {self.target_pos}")
        print(f"🤖 Solving IK using {self.method} method...")
        
        # Calculate IK solution
        if self.method == 'jacobian':
            self.robot.joint_angles = self.robot.ik_jacobian_transpose(self.target_pos)
            print("✅ Jacobian IK solution found!")
        else:
            self.robot.joint_angles = self.robot.numerical_ik(self.target_pos)
            print("✅ Numerical IK solution found!")
        
        # Get final position and error
        end_pos, _ = self.robot.forward_kinematics(self.robot.joint_angles)
        error = np.linalg.norm(end_pos - self.target_pos)
        print(f"📍 End effector position: {end_pos}")
        print(f"📏 Position error: {error:.6f}")
        print(f"🔄 Joint angles: {self.robot.joint_angles}")
        
        # Update plot
        self.update_plot()
        
    def on_key(self, event):
        """Handle key press events to switch IK methods"""
        if event.key == 'n':
            self.method = 'numerical'
            print("\n🔢 Switched to Numerical IK method")
            print("   This method uses optimization to find solutions.")
            print("   It works for any number of degrees of freedom.")
        elif event.key == 'j':
            self.method = 'jacobian'
            print("\n📐 Switched to Jacobian IK method")
            print("   This method uses the Jacobian matrix for iterative solutions.")
            print("   It's generally faster but may oscillate.")
        
        # Recalculate IK with new method
        print(f"🔄 Recalculating IK solution for target {self.target_pos}...")
        if self.method == 'jacobian':
            self.robot.joint_angles = self.robot.ik_jacobian_transpose(self.target_pos)
        else:
            self.robot.joint_angles = self.robot.numerical_ik(self.target_pos)
        
        # Get results
        end_pos, _ = self.robot.forward_kinematics(self.robot.joint_angles)
        error = np.linalg.norm(end_pos - self.target_pos)
        print(f"✅ New solution found!")
        print(f"📍 End position: {end_pos}")
        print(f"📏 Error: {error:.6f}")
        
        self.update_plot()
    
    def run(self):
        """Run the interactive demo with comprehensive instructions"""
        # Connect key press event
        self.fig.canvas.mpl_connect('key_press_event', self.on_key)
        
        print("🤖 Interactive Robot Arm IK Demo")
        print("=" * 50)
        print()
        print("🎯 WHAT IS INVERSE KINEMATICS?")
        print("   Inverse kinematics (IK) solves the problem:")
        print("   'Given a desired end-effector position, what joint angles should I use?'")
        print()
        print("🔄 HOW IT WORKS:")
        print("   1. You click to set a target position")
        print("   2. The IK algorithm calculates required joint angles")
        print("   3. The robot arm moves to reach the target")
        print("   4. You can compare different IK methods")
        print()
        print("🎮 INTERACTIVE CONTROLS:")
        print("   • Mouse Click: Set target position")
        print("   • 'n' key: Use Numerical IK method")
        print("   • 'j' key: Use Jacobian IK method")
        print("   • Close window: Exit the demo")
        print()
        print("🔬 IK METHODS EXPLAINED:")
        print("   NUMERICAL IK:")
        print("   - Uses optimization algorithms")
        print("   - Works for any number of joints")
        print("   - May get stuck in local minima")
        print("   - Generally more accurate")
        print()
        print("   JACOBIAN IK:")
        print("   - Uses mathematical Jacobian matrix")
        print("   - Iterative approach")
        print("   - Faster convergence")
        print("   - May oscillate around target")
        print()
        print("🚀 GETTING STARTED:")
        print("   Click anywhere in the plot to set a target position!")
        print("   Watch the robot arm solve the IK problem in real-time.")
        print("   Try different targets and compare IK methods.")
        print()
        
        plt.show()

def main():
    """Main function to run the interactive demo"""
    demo = InteractiveIKDemo()
    demo.run()

if __name__ == "__main__":
    main() 