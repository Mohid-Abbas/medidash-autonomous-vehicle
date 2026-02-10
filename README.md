# MediDash Autonomous Vehicle 🚑🤖

**A Medical Delivery Robot Car with Autonomous Navigation, Voice Control, and Real-Time Dashboard.**

![Project Image](assets/full_car.jpeg)

## 📌 Project Overview
**MediDash** is an intelligent autonomous vehicle designed for medical delivery tasks. Built on the **ESP32** platform, it features autonomous obstacle avoidance, voice command integration, and a graphical user interface (GUI) for remote monitoring and control.

This project demonstrates the integration of embedded systems, robotics, and high-level software control to create a functional prototype for automated hospital logistics.

---

## 🚀 Features

### 🤖 Autonomous Navigation
- **Obstacle Avoidance**: Uses Ultrasonic and IR sensors to detect and avoid obstacles in real-time.
- **Pathfinding Logic**: Autonomous decision making for navigating corridors and rooms.

### 🗣️ Voice Control
- **Hands-Free Operation**: Control the robot using voice commands via a Python-based voice recognition system.
- **Commands**: "Start Delivery", "Stop", "Go to ER", etc.

### 💻 Graphical User Interface (GUI)
- **Real-Time Dashboard**: Monitor robot status, connection, and delivery progress.
- **Manual Override**: Take control via the GUI if needed.

### 📡 IoT Connectivity
- **ESP32 Core**: Leveraging WiFi/Bluetooth for seamless communication between the robot and the control station.

---

## 🛠️ Hardware & Tech Stack

- **Microcontroller**: ESP32 Dev Module
- **Sensors**: 
    - Ultrasonic Sensor (HC-SR04)
    - IR Sensors (Obstacle/Line detection)
    - MPU6050 (IMU/Gyroscope)
- **Actuators**: DC Motors with Motor Driver (H-Bridge)
- **Power**: 18650 Li-ion Battery Pack
- **Software**: 
    - **Firmware**: C++ (Arduino IDE)
    - **Control App**: Python (Tkinter/PyQt, SpeechRecognition)

---

## 📂 Project Structure

```
medidash-autonomous-vehicle/
├── src/
│   ├── esp32_firmware.ino    # Main ESP32 firmware code
│   ├── medidash_gui.py       # Python Dashboard Application
│   └── medidash_voice.py     # Voice Control Script
├── docs/
│   ├── MediDash_Report.pdf   # Detailed project report
│   └── MediDash_Presentation.pptx # Project presentation slides
└── assets/                   # Images and Demo Video
```

---

## 🎥 Demo

> **Watch the full demo video:** [MediDash Demo](assets/MediDash_Demo.mp4)

![Front View](assets/front_led.jpg)
*Front view showing LED status indicators*

![Micro-Controller](assets/esp32_setup.jpg)
*Internal ESP32 and Sensor Wiring*

![Internal Wiring](assets/motor_driver.jpg)
*Motor Driver to Manage Speed and Direction*
---

## 👤 Author & Contact

**Muhammad Mohid Abbas**  
*AI & Robotics Enthusiast*

- 💼 **LinkedIn**: [CHECK MY PROFILE](https://www.linkedin.com/in/muhammad-mohid-abbas/)
- 🔗 **Project Post**: [View on LinkedIn](https://www.linkedin.com/posts/muhammad-mohid-abbas_artificialintelligence-roboticsengineering-activity-7408975456479248384-a1EV?utm_source=share&utm_medium=member_desktop&rcm=ACoAAGHIy6MBafWo7pNRPMR4TdSj9UQ1yrEj0Mg)
- 📧 **Email**: [mohidabbas.ai@gmail.com](mailto:mohidabbas.ai@gmail.com)
- 🐙 **GitHub**: [Mohid-Abbas](https://github.com/Mohid-Abbas)

---

## 📜 License
This project is licensed under the MIT License - see the [LICENSE](LICENSE) file for details.
