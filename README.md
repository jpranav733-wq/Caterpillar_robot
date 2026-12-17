# Caterpillar Robot

A robotics development project built using NVIDIA Jetson Nano, ESP32-S3, and Intel RealSense D435.

## Project Overview

This repository contains the software and firmware developed for the Caterpillar robot, including:

- Jetson Nano robot control server
- RealSense camera testing
- ESP32-S3 serial communication testing
- ESP32 motor controller firmware
- Battery monitoring firmware
- Robot configuration and documentation

## Hardware

- NVIDIA Jetson Nano
- ESP32-S3
- Intel RealSense D435
- Cytron motor drivers
- Brushed DC geared motors

## Repository Structure

```text
caterpillar-robot/
├── docs/
├── esp32/
│   ├── battery_monitor/
│   └── motor_controller/
├── jetson/
│   ├── camera_testing/
│   ├── esp32_testing/
│   ├── templates/
│   └── robot_server.py
├── scripts/
├── requirements.txt
├── .gitignore
└── README.md
```

## Software

- Python
- Flask
- OpenCV
- pyrealsense2
- ESP32 Arduino framework

## Development Status

Currently under development. This repository contains camera testing code, robot server software, ESP32 testing utilities, and firmware.

## Maintainer

GitHub: [@jpranav733-wq](https://github.com/jpranav733-wq)
