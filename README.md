# 🦾 BionicArm — Youbionic Robotic Hand with EMG Control

This project implements a **3D-printed Youbionic robotic arm** controlled by **electromyography (EMG) signals**.  
Muscle activity is captured using EMG sensors, filtered on an **STM32F446 microcontroller**, and mapped to servo actuation to reproduce hand gestures such as grip and pinch.

---

## 🚀 Features
- **Youbionic Arm Hardware** – fully 3D-printed open-source robotic hand/arm
- **EMG Signal Acquisition** – real-time muscle activity detection via MyoWare/EMG sensors
- **STM32F446 MCU** – embedded processing of EMG signals with low latency
- **Servo Control** – smooth actuation with safe min/max travel limits
- **Gesture Mapping** – configurable mapping from EMG thresholds to poses:
  - Rest  
  - Grip (close all fingers)  
  - Pinch (thumb + index)  

---

## 📂 Repository Structure
BionicArm/
│── README.md # Project documentation (this file)
│── final.zip # STM32 firmware source & build files
│── project_files/ # STM32CubeIDE project setup
│ ├── BionicArm.ioc # CubeMX configuration
│ ├── BionicArm Debug.launch
│ ├── STM32F446ZETX_FLASH.ld
│ └── STM32F446ZETX_RAM.ld
│
├── hardware/ # Hardware resources
│ ├── youbionic_stl/ # (Add or link official STL files here)
│ ├── wiring.png # Wiring diagram
│ └── bom.csv # Bill of materials
│
└── media/ # Images and video
├── photos/ # Build process pictures
└── demo.mp4 # Short demo video

markdown
Copy
Edit

---

## 🛠️ Hardware Requirements
- **3D-printed Youbionic arm** → [Official STL files](https://github.com/Youbionic-com/Youbionic)
- **Microcontroller** → STM32F446 (Nucleo/Discovery board)
- **Servo Driver** → PCA9685 (recommended) or direct PWM pins
- **Servos** → MG996R or equivalent (5–6 units minimum)
- **EMG Sensor** → MyoWare v2.0 (or equivalent)
- **Power Supply** → 5–6V DC, ≥3–5A depending on servo count

---

## ⚡ Quick Start
1. Clone or download this repository.  
2. Extract `final.zip` into `/firmware`.  
3. Open the project in **STM32CubeIDE**.  
4. Connect EMG sensor to ADC pin (as defined in `emg_input.c`).  
5. Connect servos to PWM outputs or PCA9685 channels (as defined in `servo_map.h`).  
6. Build and flash the firmware.  
7. Start with **no tendons attached** → verify neutral positions.  
8. Attach tendons and recalibrate EMG thresholds.  

---

## 🎛️ Calibration
- **EMG thresholds**: Adjust `EMG_BASELINE` and `THRESH_FLEX` in `emg_input.c`.  
- **Servo ranges**: Configure each joint in `servo_map.h`:  
  ```c
  {channel, minDeg, maxDeg, homeDeg}
Expand range gradually to avoid damaging tendons or servos.

Always test at low power first.

📷 Media
Add your build photos and demo video here:

/media/photos/ → Assembly and wiring pictures

/media/demo.mp4 → Short clip showing EMG control of Youbionic arm

📖 Attribution
Hardware Design → Youbionic (MIT License)

EMG Firmware Inspiration → Based on open-source EMG-controlled robotic arm projects

Modifications, integration, and documentation © Your Name, 2025

📜 License
This project is released under the MIT License.
See LICENSE for details.

pgsql
Copy
Edit

---

👉 This README is **complete and copy-paste ready**. Once you add your **photos, wiring diagram, and demo video**, your repo will look professional and showcase your work clearly.  

Do you want me to also prepare a **LinkedIn-style project description** (2–3 short paragraphs + hashtags) so you can share this repo when it’s ready?


