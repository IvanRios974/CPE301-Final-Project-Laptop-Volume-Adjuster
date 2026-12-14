# CPE301-Final-Project-Laptop-Volume-Adjuste

CPE 301: Embedded Systems Design – Final Project Part 3

Automatic Volume Adjuster

Team Information

• Group: Final Project 46 • Team Members: Ivan Rios Arellano • Course / Instructor: CPE 301 – Dr. Bashira Akter Anima

Project Overview

The Automatic Volume Adjuster is a register-level embedded system built around the Arduino Mega 2560. It continuously monitors ambient room noise using an analog sound sensor. When surrounding noise exceeds a user-adjustable threshold, a servo motor automatically actuates to lower the laptops volume so the user can hear someone speaking nearby, holding that position for 1 second after the noise subsides before restoring normal volume.

Hardware Components & Pin Mapping

• Microcontroller: Arduino Mega 2560 • Analog Sound Sensor: Connected to Pin A0 • Servo Motor: Connected to Pin 11 • RTC Module: Connected to Pin 20 and Pin 21 via hardware TWI/I2C • 4x4 Membrane Keypad: • Rows 1–4: Pins 22, 23, 24, 25 • Column 1 (Key 1 – START): Pin 2 • Columns 2–4: Pins 26, 27, 28 • 16x2 Parallel LCD: Pins 49–44 with a 10kΩ contrast potentiometer on VO • Status Indicator LEDs (with 220Ω resistors): • OFF State LED: Pin 37 • IDLE State LED: Pin 36 • ACTIVE State LED: Pin 35 • ERROR State LED: Pin 34

System States & Controls

The firmware implements a 4-state finite state machine without using Arduino I/O, delay, or Serial libraries:

OFF State: System powered down; microphone monitoring and servo actuation are disabled. Press 1 to wake the system into IDLE.
IDLE State: Actively samples room noise via ADC0 and displays live noise (N) and threshold (T) values on the LCD. Press A to increase the threshold (+5) or B to decrease it (-5).
ACTIVE State: Triggered automatically when room noise exceeds the threshold (N > T). Rotates the servo to lower laptops volume and holds for 1 second after noise drops back to normal before returning to IDLE.
ERROR State: Triggered if the microphone disconnects or outputs a stuck/saturated reading (0 or 1023). Returns the servo to its safe default position and waits for the user to press 3 (RESET) after reconnecting the sensor. • Shutdown: Pressing 2 from any active state immediately transitions the system back to OFF.
Repository Contents

• Final-Part-3.ino – Complete zero-library, register-level Arduino Mega 2560 source code • Final-Part-3-Report.pdf – Final project report including schematic diagram, state diagram, component list, results, and environmental/energy impact analysis • media – Full breadboard circuit photo, working photos of all 4 states (OFF, IDLE, ACTIVE, ERROR), and timestamped Serial Monitor screenshots

Demonstration Video

• Video Link: [Insert Public/Unlisted YouTube or Google Drive Video Link Here]
