# SLAM-Based Autonomous Mobile Robot

📸 [Live Demonstration](https://drive.google.com/file/d/1FDlniOoypnIu1xfcej0JkzB4T7ukxrxd/view?usp=drive_link)

## 📌 Overview

This project implements an **SLAM-based autonomous mobile robot** using a Raspberry Pi, capable of:

- Real-time environment mapping
- Dynamic obstacle detection
- Visual perception using monocular camera

It combines **computer vision, probabilistic mapping, and graph search algorithms** to operate in an unknown environment.

---

## ⚙️ System Architecture

Sensors → Perception → Mapping → Planning → Control → Actuation

### Modules:
- **Sensing**
  - Ultrasonic sensor (distance measurement)
  - Pi Camera (visual input)

- **Perception**
  - ORB feature detection using OpenCV
  - Keypoint extraction for scene understanding

- **Mapping**
  - 2D occupancy grid representation
  - Dynamic obstacle marking

- **Planning**
  - A* algorithm for shortest path computation

- **Control**
  - GPIO-based motor control
  - Orientation-aware movement

---

## 🔍 Key Features

- **Real-time grid-based SLAM (simplified)**
* Builds a 2D occupancy grid
* Updates map dynamically using sensor input

- **Autonomous Navigation**
* Uses A* algorithm for shortest path
* Handles dynamic obstacles with re-planning

- **Computer Vision Integration**
* ORB feature extraction from live camera feed
* Converts 2D keypoints → 3D point cloud (approximation)

- **Hardware-software integration**
* Hardware - Raspberry Pi 4 model b L298N motor driver, 4-wheel differential drive system

- **Autonomous navigation to user-defined goals**

---

## 📊 Performance Metrics

- ⏱ Control loop latency: ~200 ms  
- 📍 Grid resolution: 10 cm per cell  
- 🧮 Path planning complexity: O(N log N)  
- 🎯 Goal completion: Reliable in controlled environment
- 🚧 Obstacle detection: Real-time with ultrasonic sensor

---

## 🛠️ Tech Stack

- Python  
- OpenCV  
- NumPy  
- Matplotlib
- Raspberry Pi (GPIO)
- Linux(Raspberry Pi OS)

---

## ▶️ How to Run

```bash

python3 -m venv .venv
source .venv/bin/activate # Windows: .venv\Scripts\activate
pip install -r requirements.txt
python main.py

```
## ▶️ How to Run (Using uv)

```bash

uv venv
source .venv/bin/activate   # Windows: .venv\Scripts\activate
uv pip install -r requirements.txt
python main.py

```

> Requires Raspberry Pi with GPIO and camera module.

---

## 💡 Learnings

- Real-time system design under hardware constraints  
- Integration of perception, planning, and control  
- Handling noisy sensor data  
- Bridging algorithms with physical systems  

---

## 🚧 Future Work

- Full Visual SLAM (ORB-SLAM)
- Reinforcement Learning based A* algorithm implementation

