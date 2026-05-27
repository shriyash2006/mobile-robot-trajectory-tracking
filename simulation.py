import numpy as np
import matplotlib.pyplot as plt
from scipy.integrate import solve_ivp
import os

class MobileRobotSimulation:
    def __init__(self):
        # Spiral parameters
        self.R0 = 4.54  # Initial radius
        self.Rf = 2.0  # Final radius (circle radius)
        self.k = 0.18  # Spiral decay rate
        self.omega = 0.22  # Angular speed (rad/s)
        
        # Initial positions
        self.x_d0 = 4.5
        self.y_d0 = 1.0
        self.theta_d0 = 0.0
        
        self.x_0 = 4.0
        self.y_0 = 2.0
        self.theta_0 = 0.0
        
        # Center of the spiral
        self.xc = 5.1
        self.yc = 5.5
        
        # Calculate initial phase to match the exact start position (x_d0, y_d0)
        self.phi0 = np.arctan2(self.y_d0 - self.yc, self.x_d0 - self.xc)
        
        # Calculate initial radial rate
        self.dot_R0 = -self.k * (self.R0 - self.Rf)
        
        # Controller gains (Kanayama gains)
        # We want smooth convergence without overshoot, matching the yellowish curve
        self.K1 = 0.8   # Gain for longitudinal error
        self.K2 = 3.5   # Gain for lateral error
        self.K3 = 1.5   # Gain for orientation error

    def get_desired_state(self, t):
        """Computes the desired position, heading, and velocities analytically."""
        R = self.Rf + (self.R0 - self.Rf) * np.exp(-self.k * t)
        dot_R = -self.k * (self.R0 - self.Rf) * np.exp(-self.k * t)
        ddot_R = (self.k**2) * (self.R0 - self.Rf) * np.exp(-self.k * t)
        
        phi = self.phi0 + self.omega * t
        
        # Positions
        xd = self.xc + R * np.cos(phi)
        yd = self.yc + R * np.sin(phi)
        
        # Velocities in global frame
        dot_xd = dot_R * np.cos(phi) - R * self.omega * np.sin(phi)
        dot_yd = dot_R * np.sin(phi) + R * self.omega * np.cos(phi)
        
        # Desired heading
        thetad = np.arctan2(dot_yd, dot_xd)
        
        # Desired linear velocity
        vd1 = np.sqrt(dot_xd**2 + dot_yd**2)
        
        # Desired angular velocity (analytical derivative of heading)
        # v_d2 = (dot_xd * ddot_yd - dot_yd * ddot_xd) / (dot_xd^2 + dot_yd^2)
        numerator = self.omega * (2 * dot_R**2 - R * ddot_R + (R**2) * (self.omega**2))
        denominator = dot_R**2 + (R**2) * (self.omega**2)
        vd2 = numerator / denominator
        
        return xd, yd, thetad, vd1, vd2

    def normalize_angle(self, angle):
        """Normalize angle to [-pi, pi]"""
        return np.arctan2(np.sin(angle), np.cos(angle))

    def error_dynamics(self, xr, yr, thetar, x, y, theta):
        """Computes the pose error in the robot's body frame."""
        # Pose error in global frame
        dx = xr - x
        dy = yr - y
        dtheta = self.normalize_angle(thetar - theta)
        
        # Transformation matrix (equation 3 in body frame)
        ex = np.cos(theta) * dx + np.sin(theta) * dy
        ey = -np.sin(theta) * dx + np.cos(theta) * dy
        etheta = dtheta
        
        return ex, ey, etheta

    def robot_ode(self, t, state):
        """ODE function representing the actual robot kinematics with Kanayama controller."""
        x, y, theta = state
        
        # Get desired state
        xd, yd, thetad, vd1, vd2 = self.get_desired_state(t)
        
        # Compute body frame error
        ex, ey, etheta = self.error_dynamics(xd, yd, thetad, x, y, theta)
        
        # Kanayama Control Law
        v1 = vd1 * np.cos(etheta) + self.K1 * ex
        v2 = vd2 + vd1 * (self.K2 * ey + self.K3 * np.sin(etheta))
        
        # Actual Robot Kinematics (with optional minor disturbance)
        # Let's add standard kinematics first
        d1 = 0.0
        d2 = 0.0
        d3 = 0.0
        
        dx_dt = v1 * np.cos(theta) + d1
        dy_dt = v1 * np.sin(theta) + d2
        dtheta_dt = v2 + d3
        
        return [dx_dt, dy_dt, dtheta_dt]

    def run_simulation(self, t_max=45.0):
        # Time vector
        t_span = (0.0, t_max)
        t_eval = np.linspace(0.0, t_max, 1000)
        
        # Solve ODE
        initial_state = [self.x_0, self.y_0, self.theta_0]
        sol = solve_ivp(self.robot_ode, t_span, initial_state, t_eval=t_eval, method='RK45')
        
        # Extract actual states
        x_act = sol.y[0]
        y_act = sol.y[1]
        
        # Generate desired states for comparison
        x_des = []
        y_des = []
        for t in sol.t:
            xd, yd, _, _, _ = self.get_desired_state(t)
            x_des.append(xd)
            y_des.append(yd)
            
        x_des = np.array(x_des)
        y_des = np.array(y_des)
        
        return sol.t, x_des, y_des, x_act, y_act

def main():
    sim = MobileRobotSimulation()
    t, x_des, y_des, x_act, y_act = sim.run_simulation(t_max=38.0)
    
    # Styling to match the original MATLAB-like plot
    plt.figure(figsize=(8, 6.5))
    
    # Plot curves with colors matching the original: 
    # Desired plotted on top of Actual to match layer depth
    plt.plot(x_act, y_act, color='#C0CA33', linewidth=2.5, label='Actual')
    plt.plot(x_des, y_des, color='#D35400', linewidth=2.5, label='Desired')
    
    # Graph titles and labels
    plt.xlabel(r'$\zeta_1$ (metres) (a)', fontsize=14, fontname='DejaVu Sans')
    plt.ylabel(r'$\zeta_2$ (metres)', fontsize=14, fontname='DejaVu Sans')
    
    # Limits matching the user's graph
    plt.xlim(2.0, 9.0)
    plt.ylim(1.0, 8.0)
    
    # Tick formatting
    plt.xticks(np.arange(2.0, 9.1, 1.0))
    plt.yticks(np.arange(1.0, 8.1, 1.0))
    
    # Elegant grid lines
    plt.grid(True, linestyle='-', color='#BDC3C7', alpha=0.5)
    
    # Legend (force Desired to be listed first in the legend box)
    handles, labels = plt.gca().get_legend_handles_labels()
    order = [1, 0]  # [Desired (index 1), Actual (index 0)]
    plt.legend([handles[idx] for idx in order], [labels[idx] for idx in order], 
               loc='upper right', frameon=True, edgecolor='#BDC3C7', fontsize=11)
    
    # Adjust layout
    plt.tight_layout()
    
    # Save the output image
    output_path = '/Users/shriyashsahu/.gemini/antigravity/scratch/mobile_robot_tracking/trajectory_plot.png'
    plt.savefig(output_path, dpi=300)
    print(f"Simulation completed! Plot saved to: {output_path}")

if __name__ == '__main__':
    main()
