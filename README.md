# Smart 4WD Robot Car
### Autonomous Obstacle Avoidance & Bluetooth Control

## 1. Project Overview

The Smart 4WD Robot Car is an Arduino-based mobile robot designed to operate in two different modes: Autonomous Mode and Manual Bluetooth Control Mode.

The robot uses an ultrasonic sensor mounted on a servo motor to detect obstacles and measure distances. It can make movement decisions automatically or receive movement commands wirelessly from a smartphone via Bluetooth.

## 2. Features

- **4WD Movement:** Four-wheel drive mobility.
- **Autonomous Navigation:** Detects obstacles and navigates around them.
- **Ultrasonic Detection:** Uses HC-SR04 to measure obstacle distances.
- **Servo Scanning:** SG90 servo rotates the ultrasonic sensor to scan different directions.
- **Bluetooth Control:** Wireless control through an Android smartphone.
- **Dual Operating Modes:** Autonomous and Manual modes.
- **Emergency Stop:** Supports an emergency stop command.
- **Safety Mechanisms:** Obstacle detection and communication watchdog.

## 3. Hardware Components

| # | Component | Model |
|---|---|---|
| 1 | Microcontroller | Arduino Uno R3 |
| 2 | Motor Driver | L298N |
| 3 | Robot Chassis | 4WD |
| 4 | DC Motors | 4 × DC Gear Motors |
| 5 | Ultrasonic Sensor | HC-SR04 |
| 6 | Servo Motor | SG90 |
| 7 | Bluetooth Module | HC-05 |
| 8 | Power Supply | 2 × 18650 Batteries |
| 9 | Buzzer | Active Buzzer |
| 10 | Indicator LEDs | Green & Red LEDs |

## 4. Software and Development Tools

- Arduino IDE 2.x
- Embedded C/C++ (Arduino Programming)
- Arduino SoftwareSerial Library
- Servo Library
- Bluetooth Serial Communication

## 5. Operating Modes

### 5.1 Autonomous Mode

In Autonomous Mode, the robot moves independently and uses the HC-SR04 ultrasonic sensor to detect obstacles.

The SG90 servo rotates the sensor to scan different directions. Based on the measured distances, the robot determines a suitable movement direction to avoid obstacles.

### 5.2 Manual Bluetooth Mode

In Manual Mode, the robot receives wireless movement commands from an Android smartphone through the HC-05 Bluetooth module.

The user can control the robot's movement in real time.

## 6. Bluetooth Commands

| Command | Function |
|---|---|
| F | Move Forward |
| B | Move Backward |
| L | Turn Left |
| R | Turn Right |
| S | Stop |
| A | Autonomous Mode |
| M | Manual Mode |
| X | Emergency Stop |

Additional movement, speed, and monitoring commands are implemented in the Arduino source code.

## 7. Pin Connections

| Component | Arduino Pin |
|---|---|
| HC-05 RX/TX | D2 / D3 |
| Buzzer | D4 |
| L298N ENA | D5 |
| L298N ENB | D6 |
| L298N IN1 | D7 |
| L298N IN2 | D8 |
| SG90 Servo | D9 |
| L298N IN3 | D11 |
| L298N IN4 | D12 |
| HC-SR04 TRIG | A0 |
| HC-SR04 ECHO | A1 |
| Green LED | A2 |
| Red LED | A3 |

**Note:** A voltage divider is used on the HC-05 RX connection to protect the module from the Arduino's 5V TX signal.

## 8. How to Run the Project

1. Assemble the hardware components according to the circuit connections.
2. Connect the Arduino Uno to a computer.
3. Open the Arduino IDE.
4. Open the `Robot_Car.ino` source file.
5. Select Arduino Uno as the board.
6. Select the correct COM port.
7. Upload the program to the Arduino.
8. Pair the smartphone with the HC-05 Bluetooth module.
9. Open a compatible Bluetooth control application.
10. Start controlling the robot using the available commands.

## 9. Safety Features

- Automatic obstacle detection.
- Emergency stop command.
- Bluetooth communication watchdog.
- Motor control safety mechanisms.

## 10. Project Structure

```text
Arduino-Robot-Car/
│
├── README.md
│
└── Robot_Car.ino
```

## 11. Future Improvements

- Integration with AI-based voice commands.
- Smartphone-based graphical control interface.
- Camera-based object detection.
- Advanced autonomous navigation.

## 12. Project Information

**Project Name:** Smart 4WD Robot Car

**Platform:** Arduino Uno R3

**Programming Language:** C/C++

**Project Type:** Embedded Systems and Robotics

---

*Developed as an educational robotics project demonstrating embedded programming, motor control, ultrasonic sensing, and wireless communication.*
