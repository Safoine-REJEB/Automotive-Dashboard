# 🚗 Automotive Dashboard – Distributed Embedded Monitoring & Control System

A multi-microcontroller automotive-inspired embedded system combining **CAN bus communication, sensor acquisition, actuator control, real-time processing, and IoT-based remote monitoring**.

The project explores a distributed automotive architecture in which multiple embedded platforms cooperate to handle driver inputs, vehicle-related operations, sensor monitoring, and wireless telemetry.

---

## 📌 Project Overview

The system is built around three microcontroller platforms:

- **Arduino Uno:** Handles driver inputs, analog acquisition, and LED matrix indicators.
- **STM32F407 Discovery:** Acts as the main control unit, processing CAN messages, acquiring sensor measurements, and controlling actuators.
- **ESP32:** Provides wireless connectivity and acts as a gateway for transmitting system telemetry.

The different modules communicate through SPI, CAN, I²C, and UART interfaces. MQTT and Node-RED extend the system with remote monitoring capabilities.

## ✨ Key Features

### 1. Driver Input & Interface

The Arduino Uno handles the input interface and visual indicators.

- Potentiometer-based analog input acquisition.
- Three-state switch.
- Push-button input.
- Two daisy-chained 8×8 LED matrices for visual indication.
- SPI communication with the MCP2515 CAN controller.

### 2. CAN Bus Communication

Communication between the Arduino Uno and STM32F407 is established through a CAN interface.

- MCP2515 CAN controller.
- SN65HVD230 CAN transceiver.
- CAN High and CAN Low signal lines.
- Exchange of information between the distributed microcontroller nodes.

### 3. Sensor Acquisition & Monitoring

The STM32F407 Discovery handles measurements from several sensors:

| Component | Interface | Function |
|---|---|---|
| LM35 | ADC | Temperature measurement |
| HC-SR04 | Timer | Ultrasonic distance measurement |
| INA219 | I²C | Current measurement |

### 4. Actuator & Motor Control

The STM32F407 controls external actuators through the L298N motor driver.

- DC motor control using PWM.
- Cooling fan control.
- Timer-based actuator control.
- Monitoring of motor-related parameters.

### 5. Wireless Connectivity & IoT Monitoring

The ESP32 provides wireless connectivity to the embedded system.

- UART communication with the STM32F407.
- Wi-Fi connectivity.
- MQTT-based telemetry transmission.
- Remote monitoring through a Node-RED dashboard.

### 6. Real-Time Embedded Software

The STM32 firmware explores two implementation approaches:

- **Bare-metal programming:** Direct implementation of embedded control and monitoring operations.
- **FreeRTOS:** Task-based implementation using CMSIS-RTOS2.

The RTOS implementation separates operations into dedicated tasks for sensor acquisition, actuator control, and communication.

---

## 🏗️ System Architecture

The project follows a distributed architecture involving three microcontroller platforms, each responsible for a dedicated part of the application.

The following diagram illustrates the hardware organization, connected peripherals, sensors, actuators, and communication interfaces.

![Automotive Dashboard Hardware Architecture](docs/images/system-architecture.webp)

### 1. Arduino Uno – Driver Input Interface

The Arduino Uno handles the driver input interface and visual indicators.

**Connected components:**

- Potentiometer for analog input acquisition (ADC).
- Three-state switcher.
- Push button.
- Two 8×8 LED matrices connected in a daisy-chain configuration.

The Arduino communicates with the MCP2515 CAN controller through SPI.

### 2. CAN Communication Interface

The CAN interface connects the Arduino Uno to the STM32F407 Discovery board.

**Main components:**

- MCP2515 CAN controller.
- SN65HVD230 CAN transceiver.
- CAN High and CAN Low signal lines.

The MCP2515 interfaces with the Arduino through SPI, while the CAN transceiver provides the physical CAN bus interface on the STM32 side.

### 3. STM32F407 Discovery – Main Control Unit

The STM32F407 Discovery performs the main sensor acquisition and actuator control operations.

**Sensors:**

| Component | Interface | Function |
|---|---|---|
| LM35 | ADC | Temperature acquisition |
| HC-SR04 | Timer | Distance measurement |
| INA219 | I²C | Current measurement |

**Actuators:**

| Component | Interface | Function |
|---|---|---|
| L298N | Timer / PWM | Motor driver control |
| DC Motor | L298N outputs OUT1 / OUT2 | Motor actuation |
| Cooling Fan | L298N outputs OUT3 / OUT4 | Fan control |

### 4. ESP32 – Wireless Connectivity

The ESP32 communicates with the STM32F407 through UART.

It provides the wireless communication layer used to extend the embedded system with MQTT-based telemetry and remote monitoring.

### Communication Interfaces Summary

| Interface | Connected Components | Purpose |
|---|---|---|
| SPI | Arduino Uno ↔ MCP2515 | CAN controller communication |
| CAN | Arduino Uno ↔ STM32F407 | Inter-controller communication |
| ADC | LM35 / Potentiometer | Analog signal acquisition |
| I²C | INA219 ↔ STM32F407 | Current measurements |
| Timer | HC-SR04 ↔ STM32F407 | Distance measurement |
| PWM | STM32F407 ↔ L298N | Motor control |
| UART | STM32F407 ↔ ESP32 | Serial data exchange |
| Wi-Fi | ESP32 ↔ Network | Wireless connectivity |
| MQTT | ESP32 ↔ MQTT Broker | Telemetry communication |

---

## 🔄 System Workflow

The system operates through cooperation between the different embedded nodes.

1. **Driver Input Acquisition:** The Arduino Uno reads the potentiometer and switch states.
2. **CAN Communication:** Input information is exchanged with the STM32F407 through the CAN bus.
3. **Sensor Acquisition:** The STM32F407 acquires temperature, distance, and current measurements.
4. **Actuator Control:** The STM32 processes the system inputs and controls the DC motor and cooling fan through the L298N driver.
5. **Telemetry Exchange:** System information is transferred from the STM32F407 to the ESP32 through UART.
6. **Wireless Communication:** The ESP32 publishes telemetry through MQTT over Wi-Fi.
7. **Remote Monitoring:** Node-RED receives the telemetry and presents the system parameters through a monitoring dashboard.

---

## 🧵 Real-Time Software Implementation

An important aspect of this project is the exploration of different embedded software architectures.

The STM32F407 firmware was developed using both bare-metal programming and FreeRTOS.

The FreeRTOS implementation introduces task-based software organization, separating different responsibilities such as:

- Sensor acquisition.
- Motor and actuator control.
- UART communication.
- Telemetry handling.

This provides practical experience with real-time task scheduling, concurrent operations, peripheral management, and embedded communication.

---

## 📊 Monitoring Dashboard

The IoT layer extends the embedded system beyond local hardware interactions.

Using the ESP32, MQTT, and Node-RED, system telemetry can be transmitted wirelessly and visualized through a centralized dashboard.

The monitoring layer is intended to provide visibility into:

- Sensor measurements.
- Motor-related parameters.
- System operating states.
- Actuator information.
- Vehicle input information.

*Screenshots of the Node-RED dashboard and live monitoring can be added here.*

---

## 🛠️ Hardware Components

| Component | Role |
|---|---|
| Arduino Uno | Driver input acquisition and LED matrix control |
| STM32F407 Discovery | Main embedded control unit |
| ESP32 | Wireless communication gateway |
| MCP2515 | CAN controller |
| SN65HVD230 | CAN transceiver |
| HC-SR04 | Ultrasonic distance sensor |
| LM35 | Temperature sensor |
| INA219 | Current sensor |
| L298N | Motor driver |
| DC Motor | Motor control demonstration |
| Cooling Fan | Active cooling actuator |
| 8×8 LED Matrices | Visual indicators |
| Potentiometer | Analog input |
| Switches and Push Button | Driver input interface |

---

## 💻 Software & Technologies

| Technology | Application |
|---|---|
| Embedded C / C++ | Microcontroller firmware |
| STM32 | Embedded control and peripheral management |
| FreeRTOS | Real-time task management |
| CMSIS-RTOS2 | RTOS programming interface |
| CAN Bus | Inter-controller communication |
| SPI | CAN controller communication |
| I²C | Sensor communication |
| UART | Serial communication |
| PWM | Motor and actuator control |
| ESP32 | Wireless connectivity |
| MQTT | IoT messaging |
| Node-RED | Monitoring dashboard |
| JSON | Structured telemetry data |



## ⚠️ Disclaimer

This project is an educational automotive-inspired embedded prototype. It is not designed or validated for deployment in production vehicles or safety-critical automotive applications.

---

## 👨‍💻 Author

**Safoine Rejeb**

Industrial Electronics Engineering Student

Interested in Embedded Systems, Automotive Software, CAN Communication, and IoT.

[GitHub Profile](https://github.com/Safoine-REJEB)

---

*Developed as a practical exploration of distributed embedded systems, automotive communication networks, real-time software, and connected vehicle technologies.*
