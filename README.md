# Autonomous Weight-Based Cargo Sorting Line-Following Robot

## 1. Project Overview
This project focuses on the design, firmware development, and control of an **Autonomous Line-Following Mobile Robot (AGV)** capable of detecting payload weights and sorting cargo to designated stations without human intervention.

### Operational Workflow
1. **Navigation to Loading Zone:** Starting from the **Start** position, the robot follows a `26 mm` black track on a white arena (`3000 mm × 1500 mm`) and halts upon detecting the perpendicular stop marker (`50 mm × 26 mm`) at the **Loading Zone**.
2. **Payload Detection & Classification:** A `1 kg` or `2 kg` cargo package is manually placed onto the robot. The onboard sensing system detects the presence of the load and classifies its weight (`1 kg` vs. `2 kg`).
3. **Path Branching & Delivery:** Based on the measured weight, the robot navigates through a `R500 mm` U-turn, executes a smooth path-branching decision along `R800 mm` curves, and stops accurately at the corresponding destination (**End 1 kg** or **End 2 kg**).
<p align="center">
  <img width="600" alt="Arena Layout" src="<img width="529" height="369" alt="image" src="<img width="550" height="366" alt="image" src="https://github.com/user-attachments/assets/cb5d4cc3-ec52-4102-bd9a-4f2ba7eacf9c" />
" />" />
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
