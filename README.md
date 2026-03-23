# Vision-Based Precision Landing System 🚁🎯

A real-time computer vision controller built with Python and OpenCV that calculates 3D velocity vectors to guide an autonomous drone to a landing target. 

## 🧠 The Engineering Challenge: "The Quiet Zone"
Standard single-marker tracking fails during the final descent phase; as the camera gets closer to the ground, the marker's outer border clips out of frame, causing the drone to go blind and stop. 

**The Solution:** This project implements a **Dual-Nested Target Selector**. 
* The system actively scans for a Large Target (ID 0) for high-altitude approach.
* It simultaneously scans for a Small Target (ID 1) placed inside/next to the large one.
* The Python logic dynamically calculates the pixel dimensions and smoothly hands off the P-Controller tracking from the large marker to the small marker before the camera loses its field of view, ensuring uninterrupted guidance all the way to touchdown.

## ⚙️ Tech Stack
* **Python 3**
* **OpenCV (`opencv-contrib-python`)** for ArUco dictionary generation and pose estimation.
* **NumPy** for vector math and velocity clamping.
* **PyMAVLink** for translating pixel errors into `SET_POSITION_TARGET_LOCAL_NED` telemetry commands.

## 🚀 How It Works
1. The script establishes a UDP/TCP connection to an ArduPilot SITL (Software In The Loop) instance.
2. It captures real-time webcam frames and identifies the ArUco marker centroids.
3. A Proportional Controller (P-Controller) translates the X/Y pixel errors into Forward/Right velocity commands ($V = k_p \cdot e$).
4. The Z-axis (Altitude) uses the apparent pixel width of the marker to calculate descent velocity.
5. Safety clamps prevent the commanded velocities from exceeding safe physical limits.