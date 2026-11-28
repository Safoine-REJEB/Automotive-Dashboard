# 🚗 Automotive Dashboard – Multi-Node Embedded Monitoring & Control System

A vehicle-inspired embedded system combining **CAN bus communication, multi-microcontroller coordination, sensor acquisition, actuator control, and IoT-based remote monitoring**.

The project demonstrates a distributed automotive architecture in which multiple microcontrollers handle different responsibilities, from driver inputs and vehicle control to sensor monitoring and wireless telemetry visualization.

---

## 📌 Project Overview

The system is built around three microcontroller platforms:

- **Arduino Uno:** Handles driver inputs, lighting commands, and LED matrix indicators.
- **STM32F407 Discovery:** Acts as the main control unit, processing CAN messages, managing actuators, and acquiring sensor measurements.
- **ESP32:** Serves as the wireless communication gateway, forwarding telemetry to an MQTT-based monitoring dashboard.

The different modules communicate through CAN and UART interfaces, while MQTT provides connectivity between the embedded system and the Node-RED dashboard.

## ✨ Key Features

### 1. Driver Input & Lighting Control
- Potentiometer-based input for motor command generation.
- Turn-signal and hazard-light switches.
- LED matrix indicators.
- Transmission of lighting states and motor commands over the CAN bus.
- CAN communication using the MCP2515 CAN controller.

### 2. Motor Control & Embedded Monitoring
The STM32F407 Discovery board handles the main control and monitoring operations:

- DC motor control using PWM.
- Distance measurement using the HC-SR04 ultrasonic sensor.
- Motor current monitoring using the INA219 sensor.
- Temperature acquisition using the LM35 sensor.
- Obstacle detection and automatic motor stopping.
- Cooling fan control based on motor current and temperature thresholds.

### 3. Wireless Connectivity & IoT Monitoring
The ESP32 acts as a gateway between the embedded control system and the remote monitoring interface.

- UART communication between the STM32 and ESP32.
- JSON-based telemetry transfer.
- Wireless connectivity through Wi-Fi.
- MQTT message publishing.
- Real-time vehicle parameter visualization using Node-RED.

### 4. RTOS-Based Implementation

The STM32 firmware was developed in two versions:

- **Bare-metal implementation:** Direct execution of the embedded control and monitoring logic.
- **FreeRTOS implementation:** Modular task-based execution using CMSIS-RTOS2.

The RTOS implementation separates operations into dedicated tasks for:
- Sensor acquisition.
- Actuator and motor control.
- UART telemetry communication.

This approach provides practical experience with task scheduling, timing management, and concurrent embedded operations.

---

## 🏗️ System Architecture

The system follows a distributed architecture where each microcontroller is responsible for a dedicated part of the application.

```mermaid
flowchart TD
    subgraph NODE_A["Arduino Uno - Driver Interface"]
        A1["Potentiometer"]
        A2["Turn Signal Switch"]
        A3["Hazard Switch"]
        A4["LED Matrices"]
        A1 --> A5["Input Processing"]
        A2 --> A5
        A3 --> A5
        A5 --> A4
    end

    subgraph NODE_B["STM32F407 - Main Control Unit"]
        B1["CAN Message Processing"]
        B2["Sensor Acquisition"]
        B3["Motor & Actuator Control"]
        B4["PWM Motor Control"]
        B5["Cooling Fan Control"]
        B1 --> B3
        B2 --> B3
        B3 --> B4
        B3 --> B5
    end

    subgraph NODE_C["ESP32 - IoT Gateway"]
        C1["UART Reception"]
        C2["JSON Telemetry"]
        C3["Wi-Fi / MQTT"]
        C1 --> C2
        C2 --> C3
    end

    subgraph CLOUD["Monitoring Layer"]
        D1["MQTT Broker"]
        D2["Node-RED Dashboard"]
        D1 --> D2
    end

    NODE_A <-->|"CAN Bus / MCP2515"| NODE_B
    NODE_B -->|"UART"| NODE_C
    NODE_C -->|"Wi-Fi / MQTT"| D1
```

### Communication Interfaces

| Interface | Purpose |
|---|---|
| CAN Bus | Communication between Arduino Uno and STM32F407 |
| UART | Telemetry exchange between STM32F407 and ESP32 |
| Wi-Fi | Wireless network connectivity |
| MQTT | Telemetry publishing and remote monitoring |
| PWM | Motor speed/control signal generation |

---

## 🛠️ Hardware Components

| Component | Purpose |
|---|---|
| Arduino Uno | Driver inputs and lighting interface |
| STM32F407 Discovery | Main embedded control unit |
| ESP32 | Wireless communication gateway |
| MCP2515 | CAN bus controller |
| HC-SR04 | Ultrasonic distance measurement |
| INA219 | Current monitoring |
| LM35 | Temperature measurement |
| DC Motor | Motor control demonstration |
| Cooling Fan | Temperature/current-based cooling |
| LED Matrices | Lighting and indicator visualization |
| Potentiometer | Analog command input |
| Switches | Turn-signal and hazard inputs |

## 💻 Software & Technologies

| Technology | Application |
|---|---|
| Embedded C / C++ | Microcontroller firmware |
| STM32 | Embedded control and peripheral management |
| FreeRTOS | Real-time task management |
| CMSIS-RTOS2 | RTOS API and task management |
| CAN Protocol | Inter-controller communication |
| UART | Serial telemetry transmission |
| MQTT | IoT messaging |
| ESP32 | Wi-Fi connectivity |
| Node-RED | Monitoring dashboard |
| JSON | Structured telemetry data |

---

## ⚙️ System Workflow

1. Driver inputs are acquired by the Arduino Uno.
2. The Arduino processes the input states and sends motor commands and lighting information through CAN.
3. The STM32F407 receives CAN messages and executes the corresponding control operations.
4. Sensors continuously provide information about distance, motor current, and temperature.
5. The STM32 processes these measurements and manages the motor and cooling fan accordingly.
6. Telemetry information is transferred to the ESP32 through UART using JSON messages.
7. The ESP32 publishes the received information through MQTT over Wi-Fi.
8. Node-RED receives the telemetry and presents the system parameters through a monitoring dashboard.

---

## 🔄 Development & Implementation

One of the main objectives of this project was to explore different approaches to embedded software organization.

The STM32 firmware was initially developed using a bare-metal approach, followed by a FreeRTOS-based implementation.

The RTOS version introduced task separation for sensor acquisition, actuator control, and communication, providing practical experience with:

- Periodic task scheduling.
- Concurrent embedded operations.
- Inter-task coordination.
- Peripheral management.
- Communication between distributed embedded nodes.

---

## 📊 Monitoring Dashboard

The Node-RED dashboard provides a centralized view of the embedded system's operating parameters.

The monitored information includes:

- Motor command and operating state.
- Temperature measurements.
- Obstacle detection status.
- Cooling fan status.
- Driver lighting and indicator inputs.

*Dashboard screenshots and demonstration media can be added here.*

---

## 🎯 Project Objectives & Learning Outcomes

This project provided practical experience in several areas of embedded and automotive-oriented development:

- Designing a distributed multi-microcontroller architecture.
- Implementing CAN-based communication.
- Developing embedded firmware for STM32 and ESP32 platforms.
- Acquiring and processing sensor measurements.
- Controlling actuators using PWM.
- Exploring real-time operating systems with FreeRTOS.
- Implementing UART-based inter-controller communication.
- Integrating MQTT and Wi-Fi connectivity.
- Developing remote monitoring interfaces using Node-RED.

## 🚀 Future Improvements

Potential extensions include:

- Integrating CAN message filtering and additional diagnostic mechanisms.
- Implementing fault detection and error handling.
- Extending telemetry with additional vehicle parameters.
- Adding data logging and historical visualization.
- Improving communication security and reliability.
- Developing a more advanced automotive dashboard interface.

---

## ⚠️ Disclaimer

This project is an educational automotive-inspired embedded prototype. It is not designed or validated for deployment in production vehicles or safety-critical automotive applications.

---

## 👨‍💻 Author

**Safoine Rejeb**

Industrial Electronics Engineering Student

Interested in Embedded Systems, Automotive Software, CAN Communication, and IoT.

[GitHub Profile](https://github.com/Safoine-REJEB)

---

*Developed as a practical exploration of embedded control systems, inter-microcontroller communication, and connected automotive applications.*
