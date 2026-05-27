# Mobile Robot Trajectory Tracking using Kanayama Controller

A high-fidelity Python simulation of a nonholonomic (unicycle-type) mobile robot tracking a desired spiral trajectory using the classical **Kanayama Control Law**.

The project simulates both the desired trajectory (a spiral path transitioning into a circle of radius 2.0m) and the actual robot trajectory starting from a different initial pose, showing smooth and stable convergence.

---

## 📈 Trajectory Tracking Result

The plot below demonstrates the actual trajectory (yellow-green) converging seamlessly onto the desired trajectory (orange-red) using the tracking controller:

![Trajectory Plot](trajectory_plot.png)

---

## 🧮 Mathematical Formulation

### 1. Desired Trajectory (Spiral Path)
The reference spiral path is defined analytically:
- **Radius**: $R(t) = R_f + (R_0 - R_f) e^{-k t}$
- **Angular Position**: $\phi(t) = \phi_0 + \omega t$
- **Desired Heading**: $\theta_d(t) = \text{atan2}(\dot{y}_d, \dot{x}_d)$
- **Reference Linear Velocity**: $v_{d1}(t) = \sqrt{\dot{x}_d^2 + \dot{y}_d^2}$
- **Reference Angular Velocity**: $v_{d2}(t) = \frac{\omega (2 \dot{R}^2 - R \ddot{R} + R^2 \omega^2)}{\dot{R}^2 + R^2 \omega^2}$

### 2. Error Model (Body Frame)
The pose error in the robot's local coordinate frame is modeled by Kanayama's transformation:
$$\begin{bmatrix} e_x \\ e_y \\ e_\theta \end{bmatrix} = \begin{bmatrix} \cos \theta & \sin \theta & 0 \\ -\sin \theta & \cos \theta & 0 \\ 0 & 0 & 1 \end{bmatrix} \begin{bmatrix} x_d - x \\ y_d - y \\ \theta_d - \theta \end{bmatrix}$$

### 3. Kanayama Control Law
The feedback control velocities $v_1$ (linear) and $v_2$ (angular) are:
$$v_1 = v_{d1} \cos e_\theta + K_1 e_x$$
$$v_2 = v_{d2} + v_{d1} (K_2 e_y + K_3 \sin e_\theta)$$

---

## 🚀 Getting Started

### 📋 Prerequisites
- Python 3.10+
- Pip

### 🛠️ Installation & Setup

1. **Clone this repository** (replace with your repo URL):
   ```bash
   git clone https://github.com/yourusername/mobile-robot-trajectory-tracking.git
   cd mobile-robot-trajectory-tracking
   ```

2. **Create a virtual environment**:
   ```bash
   python3 -m venv venv
   ```

3. **Activate the virtual environment**:
   - On macOS/Linux:
     ```bash
     source venv/bin/activate
     ```
   - On Windows:
     ```bash
     venv\Scripts\activate
     ```

4. **Install dependencies**:
   ```bash
   pip install numpy scipy matplotlib
   ```

5. **Run the simulation**:
   ```bash
   python simulation.py
   ```
   This will run the simulation and save the output plot as `trajectory_plot.png`.
