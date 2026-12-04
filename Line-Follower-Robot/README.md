# Line Follower Robot (LFR)

## Objective & Motivation
I built this project to move beyond textbook theory and get hands-on experience with robotics. My main goal was to create an autonomous robot that can detect and follow a black path on a white surface. Through this build, I wanted to understand how sensors read real-world data and how a microcontroller controls motors based on those inputs.

## Components Used
* Arduino Uno
* L298N Motor Driver Module
* IR Sensor Modules
* DC Gear Motors and Wheels
* Robot Chassis
* Li-ion Battery Pack and Jumper Wires

## Circuit Connections
Here is a brief overview of how the main parts are wired together:
* **IR Sensors to Arduino:** The VCC and GND pins of the IR sensors connect to the 5V and GND pins of the Arduino. The digital output pins (`OUT`) connect to the Arduino digital pins (e.g., `D2`, `D3`).
* **L298N Motor Driver to Arduino:** The input pins (`IN1`, `IN2`, `IN3`, `IN4`) connect to Arduino digital pins (`D8`, `D9`, `D10`, `D11`) to control motor direction. The enable pins (`ENA`, `ENB`) connect to PWM pins (`D5`, `D6`) to control speed.
* **Motors to L298N:** The left and right DC motors connect to the `OUT1/OUT2` and `OUT3/OUT4` terminals of the motor driver.
* **Power Supply:** The battery pack connects to the `12V` and `GND` pins of the L298N. The Arduino gets power from the 5V output of the driver (or a separate power source), sharing a common ground (`GND`).

## How It Works
* The IR sensors continuously scan the floor beneath the robot.
* A white surface reflects the infrared light back to the sensor, while a black line absorbs it.
* Based on this reflection, the sensors send `HIGH` or `LOW` signals to the Arduino.
* The Arduino processes these signals and tells the L298N driver to adjust the left and right motor speeds so the robot stays on the track.

## Challenges Faced
Building this robot did not go smoothly on the first try. Here are a few problems I ran into and fixed:
* **Sensor Calibration:** Room lighting affected the IR sensor readings at first. I had to carefully adjust the small potentiometers on the sensors to get accurate readings on the track.
* **Overshooting Sharp Turns:** When the motors ran at full speed, the robot would miss sharp curves and go off the line. Lowering the base PWM speed in the code solved this issue.
* **Battery Voltage Drop:** As the battery drained, the motors slowed down and behaved differently. Using fully charged batteries kept the movement consistent during testing.

## Files Included
* `line_follower.ino` – The main Arduino code for the robot.
* `lfr_demo.mp4` – A short video showing the robot following the track.

