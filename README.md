# Reaction-Wheel Inverted Pendulum — Real-Time LQR Control

An end-to-end **mechatronics, state-space control, and embedded deployment** project: stabilizing an underactuated **Reaction-Wheel Inverted Pendulum (RWIP)** upright in real time using **Linear Quadratic Regulator (LQR)** feedback, a **custom register-level I2C IMU Stateflow driver**, complementary sensor fusion, and quadrature encoder velocity estimation — modeled, simulated, and deployed via **MATLAB / Simulink & Stateflow** onto **Arduino** and **ESP32** hardware.

<p align="center">
  <img src="docs/demo.gif" alt="Reaction-Wheel Inverted Pendulum Balancing Under Real-Time LQR Control" width="320"/>
</p>
<p align="center">
  <em>Real-time hardware stabilization with live serial telemetry plotted on the host laptop.</em>
</p>

---

## Highlights & Engineering Skills Demonstrated

- **Nonlinear Dynamics & Optimal Control (LQR):** Derived and simulated the nonlinear coupled pendulum–flywheel dynamics (`ReactionWheel_NonLinear_Model_LQR.slx`), linearized around the unstable upright equilibrium, and synthesized full-state LQR feedback $u = -K x$ on $x = [\theta,\; \dot{\theta},\; \dot{\phi}]^T$.
- **Custom Register-Level IMU Stateflow Driver:** Built a deterministic Stateflow FSM for I2C IMU initialization (`WHO_AM_I` verification, power management, sample-rate divider, DLPF bandwidth, accelerometer/gyro full-scale config, FIFO/interrupt setup) and **automated startup bias calibration** across all 6 IMU axes before arming the motor.
- **Real-Time Sensor Fusion:** Combined trapezoidal gyroscope integration with thresholded accelerometer tilt (`atan2`) using custom discrete first-order **high-pass + low-pass complementary filters** to estimate drift-free pendulum angle $\theta$ and angular rate $\dot{\theta}$.
- **Supervisory Safety State Machine:** Stateflow control supervisor holds the actuator safely disabled (`Freeze`, $V = 0$) during sensor initialization/calibration and transitions cleanly into closed-loop LQR control once calibration succeeds (`flag == 1`).
- **Embedded Hardware Deployment & Live Telemetry:** Deployed real-time control loops to both **Arduino** and **ESP32** targets with 4× quadrature encoder decoding, PWM + H-bridge direction actuation, and real-time UART serial streaming to a host Simulink telemetry viewer (`Arduino_Reader.slx`).

---

## System Architecture

```mermaid
flowchart LR
    subgraph SENS["Sensing & State Estimation"]
        IMU["6-Axis IMU<br/>(Register-Level I2C FSM<br/>+ Startup Bias Calibration)"] --> COMP["Complementary Filter<br/>(HPF Gyro Trapezoidal Int.<br/>+ LPF Accel atan2)"]
        ENC["Quadrature Encoder<br/>(4× Decoding + 1/Ts)"] --> WVEL["Wheel Rate φ̇"]
    end

    COMP -->|"θ, θ̇"| SUP["Stateflow Supervisor<br/>Freeze (Calibrating) → LQR"]
    WVEL -->|"φ̇"| SUP
    SUP -->|"u = −K [θ, θ̇, φ̇]ᵀ"| ACT["PWM + H-Bridge Direction"]
    ACT --> PLANT["Reaction-Wheel Pendulum<br/>(DC Motor + Flywheel)"]
    PLANT --> IMU
    PLANT --> ENC
    SUP -.->|"UART Serial"| HOST["Host Telemetry Viewer<br/>(Arduino_Reader.slx)"]
```

### State-Space LQR Control Law
The pendulum is stabilized around the upright equilibrium $\theta = 0$ by accelerating the reaction wheel to generate opposing reaction torque on the pendulum body:

$$x = \begin{bmatrix} \theta \\ \dot{\theta} \\ \dot{\phi} \end{bmatrix}, \qquad u = -K x$$

- $\theta, \dot{\theta}$: pendulum tilt angle and angular velocity (from complementary-filtered IMU)
- $\dot{\phi}$: reaction-wheel angular velocity (from quadrature encoder, $\Delta\phi = \frac{2\pi}{4 R_e}$ per count)
- Simulated nonlinear-model LQR gain vector: $K = \begin{bmatrix} -136.37 & -17.75 & -1.02 \end{bmatrix}$

---

## Repository Contents

| File | Description |
|---|---|
| [`ReactionWheel_NonLinear_Model_LQR.slx`](ReactionWheel_NonLinear_Model_LQR.slx) | Nonlinear reaction-wheel inverted pendulum plant model & LQR closed-loop simulation for offline gain tuning and verification. |
| [`InvertedPendulum_LQR.slx`](InvertedPendulum_LQR.slx) | Real-time **Arduino** deployment model: custom register-level I2C IMU Stateflow driver + bias calibration, complementary filter, quadrature encoder wheel speed, supervisory `Freeze → LQR` state machine, PWM/H-bridge motor drive, and serial telemetry transmit. |
| [`InvertedPendulum_ESP.slx`](InvertedPendulum_ESP.slx) | Real-time **ESP32** deployment variant with 3-axis IMU fusion, encoder velocity estimation, and LQR actuator output. |
| [`Arduino_Reader.slx`](Arduino_Reader.slx) | Host-side Simulink serial receiver (`Serial Receive`) for live plotting of pendulum angle (deg), rates, and controller states during hardware runs. |
| [`docs/demo.gif`](docs/demo.gif) | Recorded hardware balancing demonstration. |

---

## Requirements & How to Run

### Software
- **MATLAB / Simulink** & **Stateflow**
- **Control System Toolbox** (for offline LQR gain computation)
- **Simulink Support Package for Arduino Hardware** (`arduinolib`, `arduinosensorlib`)
- **Instrument Control Toolbox** *(optional, for live host plotting with `Arduino_Reader.slx`)*

### Hardware
- **Microcontroller:** Arduino or ESP32
- **Sensors:** 6-axis I2C IMU (MPU-series) + quadrature rotary encoder on the reaction-wheel motor shaft
- **Actuation:** DC motor with reaction wheel (flywheel) + H-bridge motor driver (PWM + direction pins)

### Workflow
1. **Offline Simulation & Tuning:** Open `ReactionWheel_NonLinear_Model_LQR.slx` in Simulink to simulate the nonlinear plant and tune the LQR state-feedback gains $K$.
2. **Hardware Deployment:** Open `InvertedPendulum_LQR.slx` (Arduino) or `InvertedPendulum_ESP.slx` (ESP32), configure the sample time `Ts`, encoder resolution `Re`, and hardware pins in the workspace/model settings, and click **Build, Deploy & Start**.
3. **Startup Calibration & Balancing:** Hold the pendulum steady briefly during startup so the IMU Stateflow driver finishes zero-bias calibration (`flag == 1`), then release near upright — the controller automatically engages LQR stabilization.
4. **Live Telemetry *(optional)*:** Run `Arduino_Reader.slx` on the host PC with the matching COM port to visualize live angle and control signals.
