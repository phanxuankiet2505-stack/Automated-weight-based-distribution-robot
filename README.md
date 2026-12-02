# Autonomous Weight-Based Cargo Sorting Line-Following Robot

## 1. Project Overview
This project focuses on the design, firmware development, and control of an **Autonomous Line-Following Mobile Robot (AGV)** capable of detecting payload weights and sorting cargo to designated stations without human intervention.

### Operational Workflow
1. **Navigation to Loading Zone:** Starting from the **Start** position, the robot follows a `26 mm` black track on a white arena (`3000 mm × 1500 mm`) and halts upon detecting the perpendicular stop marker (`50 mm × 26 mm`) at the **Loading Zone**.
2. **Payload Detection & Classification:** A `1 kg` or `2 kg` cargo package is manually placed onto the robot. The onboard sensing system detects the presence of the load and classifies its weight (`1 kg` vs. `2 kg`).
3. **Path Branching & Delivery:** Based on the measured weight, the robot navigates through a `R500 mm` U-turn, executes a smooth path-branching decision along `R800 mm` curves, and stops accurately at the corresponding destination (**End 1 kg** or **End 2 kg**).

<p align="center">
  <img width="600" alt="Arena Layout" src="https://github.com/user-attachments/assets/cb5d4cc3-ec52-4102-bd9a-4f2ba7eacf9c" />
  <br>
  <em>Figure 1: Arena layout for the weight-based cargo sorting robot</em>
</p>

### Technical Specifications & Performance Targets
| Parameter | Specification / Requirement |
| :--- | :--- |
| **Track Environment** | `26 mm` black line on a white surface (`3000 × 1500 mm` arena layout) |
| **Minimum Operating Speed** | `≥ 0.1 m/s` |
| **Line-Tracking Accuracy** | `± 3 mm` (measured from left/right line edges) |
| **End-Position Stopping Error** | `± 5 mm` |
| **Payload Classification** | `1 kg` vs. `2 kg` discrete cargo loads |

### Hardware & Control Highlights
- **Microcontroller & Toolchain:** **STM32F103C8T6**, programmed in **Embedded C** using **STM32CubeMX** and **Keil uVision 5 (MDK-ARM)**.
- **Sensing & Actuation:** **7-channel IR Line Sensor Array (TCRT5000)**, **Load Cell + HX711** weight sensing module, and **DC Gear Motors with Encoders + TB6612FNG Driver**.
- **Control Algorithm:** Closed-loop **PID line-following control** tuned to maintain `± 3 mm` tracking precision across straight segments (`2000 mm` / `1500 mm`) and curved intersections (`R500` / `R800`), paired with state-machine logic for intersection branching.

---

## 2. System Architecture & Hardware Components

### Hardware Bill of Materials (BOM)
- **Microcontroller:** **STM32F103C8T6** (ARM Cortex-M3), configured via **STM32CubeMX** and programmed in **Embedded C** (Keil uVision 5).
- **Line-Tracking Sensor Array:** **7-Channel IR Sensor Array (TCRT5000)** mounted at the front chassis to detect the `26 mm` black track and `50 × 26 mm` perpendicular stop markers.
- **Weight Sensing Module:** **Load Cell + HX711 24-bit ADC** integrated into the cargo platform to detect load placement and classify `1 kg` vs. `2 kg` packages.
- **Drive System & Actuators:** Two **DC Gear Motors with Quadrature Encoders** in a differential-drive configuration, driven by a **TB6612FNG** dual H-bridge motor driver.
- **Power Management:** **LiPo Battery** regulated via **5V DC-DC Buck Converters (LM2596)** to provide stable power rails for the motors, sensors, and `3.3V / 5V` logic circuits.

### System Block Diagram & Electrical Schematic
<p align="center">
  <img width="700" alt="Electrical System Schematic" src="https://github.com/user-attachments/assets/b39b9014-4f35-4a19-856f-075fd945e673" />
  <br>
  <em>Figure 2: Electrical system schematic diagram</em>
</p>

---

## 3. Control Algorithm & State Machine

### 1. Closed-Loop PID Line-Tracking Control
* **Position Error Calculation:** Weighted sensor values from the **7-channel IR array** are mapped to a continuous lateral offset (`error` ranging from `-3` to `+3`), allowing sub-sensor resolution across the `26 mm` black track.
* **PID Speed Differential:** A discrete **PID controller** computes the steering correction (`u = Kp*e + Ki*∫e + Kd*de/dt`) and adjusts the PWM duty cycles of the left and right DC motors (`Base_Speed ± u`) via **TB6612FNG**, keeping tracking error within **`± 3 mm`** across straight paths and `R500 / R800` curves.

### 2. Operational Finite State Machine (FSM)
The main firmware loop executes a deterministic state machine to handle the entire cargo-sorting workflow:
1. **`STATE_FOLLOW_TO_LOAD`:** Follows the main black track at `≥ 0.1 m/s` until all 7 IR sensors simultaneously detect the `50 mm × 26 mm` perpendicular stop marker at the **Loading Zone**.
2. **`STATE_WEIGH_CARGO`:** Applies active braking to halt the robot, reads and filters raw 24-bit data from the **Load Cell + HX711**, waits for weight stabilization, and classifies the package (`1 kg` vs. `2 kg`).
3. **`STATE_NAVIGATE_AND_BRANCH`:** Resumes PID line tracking through the `R500 mm` U-turn. Upon approaching the `R800 mm` bifurcation, the controller biases the sensor weighting to follow either the left branch (`1 kg`) or right branch (`2 kg`).
4. **`STATE_FINAL_STOP`:** Detects the end-of-track marker and stops the robot within the **`± 5 mm`** positional tolerance.

---

## 4. Repository Structure & Build Guide

```text
├── Core/                 # Application source code (main.c, PID & HX711 drivers, interrupts)
├── Drivers/              # STM32F1xx HAL and CMSIS hardware abstraction libraries
├── MDK-ARM/              # Keil uVision 5 project configuration files (*.uvprojx)
├── *.ioc                 # STM32CubeMX pinout, clock, and peripheral configuration file
└── README.md             # Project documentation
