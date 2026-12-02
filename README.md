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

### 1. High-Speed Sensor Acquisition & Dual-Loop PID Control
* **DMA-Driven Line Position Estimation:** All 7 analog IR sensors (`PA1–PA7`) are continuously sampled via **ADC1 with DMA** and normalized (`0–1000`) using calibrated min/max thresholds. A weighted centroid algorithm (`[-1500, -1000, -500, 0, +500, +1000, +1500]`) computes continuous lateral position error (`error_line`).
* **Cascaded / Dual PID Architecture:**
  * **Inner Velocity Loop (PI):** Uses quadrature encoder feedback (`1320 CPR` on `TIM2` & `TIM4`, `80 mm` wheel diameter) to regulate left and right motor speeds (`Kp = 3.0`, `Ki ≈ 18.3–18.5`) with anti-windup clamping and dynamic speed profiling (decelerating from `100 RPM` to `35 RPM` before sharp turns and stop zones).
  * **Outer Steering Loop (PD):** Runs every `10 ms` (`Kp = 1.5`, `Kd = 0.5`) to apply differential PWM steering corrections (`pwmL + correction`, `pwmR - correction`), maintaining `± 3 mm` line-tracking accuracy.

### 2. Operational Finite State Machine (5-State FSM)
The main control loop (`line_state_machine_step()`) governs the cargo delivery sequence across five states:
1. **`LS_LINE_FOLLOW`:** Tracks the `26 mm` black line with encoder-based velocity profiling until the middle three sensors (`cam_raw[2..4] > 1000`) detect the `50 × 26 mm` stop marker at the **Loading Zone**.
2. **`LS_STOP_WAIT_WEIGHT`:** Halts both motors and polls the **HX711** load cell every `50 ms`. Once a payload (`> 50 g`) is detected, it waits `1000 ms` for mechanical stabilization, classifies the load (`800–1200 g` $\rightarrow$ `force_left = 1` for **1 kg**; `1700–2500 g` $\rightarrow$ `force_right = 1` for **2 kg**), and resets PID integrators before resuming motion.
3. **`LS_TURN_LEFT` / `LS_TURN_RIGHT`:** At the `R800 mm` bifurcation marker, executes a timed differential-drive turn (`500 ms` biased PWM) to lock onto the target branch (`1 kg` left vs. `2 kg` right) and resets line PID error.
4. **`LS_STOP_WAIT_SIGNAL`:** Detects the end-of-track white gap (`all 7 sensors < 300`) after branching and brakes the robot within the `± 5 mm` stopping tolerance.

---

## 4. Repository Structure & Build Guide

```text
├── Core/                 # Application source code (main.c, PID & HX711 drivers, interrupts)
├── Drivers/              # STM32F1xx HAL and CMSIS hardware abstraction libraries
├── MDK-ARM/              # Keil uVision 5 project configuration files (*.uvprojx)
├── *.ioc                 # STM32CubeMX pinout, clock, and peripheral configuration file
└── README.md             # Project documentation
```

---

## 5. Hardware Prototype & Testing Demonstration
### Assembled Hardware & Mechanical Design

<table align="center">
  <tr>
    <th colspan="2" align="center">Overall Robot Prototype</th>
  </tr>
  <tr>
    <td align="center"><img height="220" alt="Prototype View 1" src="https://github.com/user-attachments/assets/896f9e25-0663-4712-a843-b179897f26d0" /></td>
    <td align="center"><img height="220" alt="Prototype View 2" src="https://github.com/user-attachments/assets/5e4c2a4e-4bbc-4c76-8309-5577e2bca1cd" /></td>
  </tr>
  <tr>
    <td align="center"><img height="240" alt="Prototype View 3" src="https://github.com/user-attachments/assets/8ec0673a-9fec-47f0-90df-c1566614700c" /></td>
    <td align="center"><img height="240" alt="Prototype View 4" src="https://github.com/user-attachments/assets/a9890956-78ad-4ea9-9a1a-9f765d73ec0a" /></td>
  </tr>
</table>

### Autonomous Sorting & Line-Tracking Demo

#### 1. Test Scenario 1: `1 kg` Payload Delivery (Left Branching)
* **Operational Sequence:** The robot navigates from Start to the Loading Zone, halts upon detecting the stop marker, classifies the `1 kg` payload via the HX711 load cell, executes the `R500` U-turn, and branches left along the `R800` curve to stop at **End 1 kg** within `± 5 mm`.

<p align="center">
  <!-- Kéo thả trực tiếp file video chạy tải 1 kg (.mp4) vào dòng này -->
https://github.com/user-attachments/assets/c60280cf-0b42-4228-b128-41eac774af43
</p>

---

#### 2. Test Scenario 2: `2 kg` Payload Delivery (Right Branching)
* **Operational Sequence:** After halting at the Loading Zone and classifying the `2 kg` payload, the robot navigates the `R500` U-turn and branches right along the `R800` curve to halt accurately at **End 2 kg** within `± 5 mm`.

<p align="center">
  <!-- Kéo thả trực tiếp file video chạy tải 2 kg (.mp4) vào dòng này -->
https://github.com/user-attachments/assets/9ba1fda2-eb1f-421c-9851-7c318999cf5b
</p>
