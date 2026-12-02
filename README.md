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
* **Microcontroller & Toolchain:** **[STM32F103C8T6]**, programmed in **Embedded C** using **STM32CubeMX** and **Keil uVision 5 (MDK-ARM)**.
* **Sensing & Actuation:** **[7-channel IR Line Sensor Array / TCRT5000]**, **[Load Cell + HX711 / Weight Sensing Mechanism]**, and **[DC Gear Motors with Encoders + TB6612 Driver]**.
* **Control Algorithm:** Closed-loop **PID line-following control** tuned to maintain `± 3 mm` tracking precision across straight segments (`2000 mm` / `1500 mm`) and curved intersections (`R500` / `R800`), paired with state-machine logic for intersection branching.
## 2. System Architecture & Hardware Components

### Hardware Bill of Materials (BOM)
* **Microcontroller:** **[STM32F103C8T6 / STM32F407...]** (ARM Cortex-M3/M4), configured via **STM32CubeMX** and programmed in **Embedded C** (Keil uVision 5).
* **Line-Tracking Sensor Array:** **[5-Channel / 8-Channel IR Sensor Array (e.g., TCRT5000)]** mounted at the front chassis to detect the `26 mm` black track and `50 × 26 mm` perpendicular stop markers.
* **Weight Sensing Module:** **[Load Cell (5 kg) + HX711 24-bit ADC / Spring-Loaded Limit Switch Mechanism]** integrated into the cargo platform to detect load placement and classify `1 kg` vs. `2 kg` packages.
* **Drive System & Actuators:** Two **[DC Gear Motors (with Quadrature Encoders)]** in a differential-drive configuration, driven by a **[L298N / TB6612FNG]** dual H-bridge motor driver.
* **Power Management:** **[7.4V / 11.1V LiPo Battery]** regulated via **[LM2596 / MP1584 DC-DC Buck Converters]** to provide isolated power rails for the motors and `3.3V / 5V` logic circuits.

### System Block Diagram (Signal & Power Flow)
<p align="center">
  <<img width="1303" height="936" alt="image" src="https://github.com/user-attachments/assets/b39b9014-4f35-4a19-856f-075fd945e673" />>
  <br>
  <em>Figure 2: Electrical system schematic diagram</em>
</p>
