# Course Alignment Map — TEK5030 & FYS4240

Maps each `sentinel-turret` subsystem and experiment to Spring 2027 UiO course topics so every implementation step directly builds exam and lab intuition.

## TEK5030 — Maskinsyn (Computer Vision)

| Course Week & Topic | Key Concepts / Labs | `sentinel-turret` Implementation |
| :--- | :--- | :--- |
| **W02: Image Formation** | Pinhole model, intrinsic matrix $K$, projective geometry (`lab-transformations`) | `vision_cpp/include/sentinel/camera_model.hpp` — pixel $(u,v) \to$ bearing $(\Delta\theta_{\text{pan}}, \Delta\theta_{\text{tilt}})$ |
| **W05: Deep Learning** | Pretrained CNNs, ONNX / OpenCV DNN (`lab-dnn`, `opencv_zoo`) | `ai_service/` — FP32 vs. ONNX INT8 inference + confidence drift (`EXP-003`) |
| **W06: Feature Detection** | Robust estimation with RANSAC (`robust-estimation-with-ransac_2023.pdf`) | `vision_cpp/include/sentinel/lidar_fusion.hpp` — 1D RANSAC depth inlier consensus inside bbox (`EXP-004`) |
| **W08: 3D Pose & Lie Theory** | Rotations $SO(3)$, rigid transforms $SE(3)$, frame chaining (`lab-camera-pose`) | `vision_cpp/` — explicit $T_{CL}$ (LiDAR $\to$ Camera) and $T_{BC}(\psi, \theta)$ (Base $\to$ Camera) |
| **W09: Single-View Geometry** | Chessboard calibration (`camera_calibration.pdf`, `chessboard_w8_h5_a4.pdf`), lens distortion | Calibrate USB webcam (`K`, $k_1, k_2, p_1, p_2, k_3$) into YAML config |

## FYS4240 — Data Acquisition & Control

| Course Lecture / Exam Topic | Key Concepts | `sentinel-turret` Implementation |
| :--- | :--- | :--- |
| **L3-2: Computer Buses & Interfaces** | Async UART/RS232 (`115200` 8N1), framing overhead | `firmware/include/serial_protocol.h` — ASCII CSV vs. packed binary + checksum (`EXP-005`) |
| **L4–L5: PC-Based DAQ** | Producer–consumer architecture, FIFO/circular buffers, overflow/drop detection, file formats | `ai_service/src/sentinel_ai/daq_logger.py` — bounded queue decoupling capture from disk writes |
| **L5 / Exam Slide 11: Timing & Sync** | Hardware vs. software timing, clock drift, timestamping | MCU `micros()` 100 Hz deterministic tick + host monotonic timestamp per packet |
| **L6 / Exam Slides 12–13: Arduino** | Deterministic `loop()`, ASCII vs. binary serial trade-offs | `firmware/src/main.cpp` + `serial_protocol.h` + `EXP-005` |
| **L7: Data Processing** | Causal online filtering vs. offline zero-phase (`filtfilt`), moving average phase lag | `EXP-002` — compare online causal filters against offline zero-phase reference in Python |
| **L11: Data Fusion & Estimation** | Kalman filter equations, $Q/R$ tuning, Alpha filter vs. KF | `vision_cpp/src/kalman_filter.cpp` — Raw $\to$ Moving Avg $\to$ Alpha $\to$ Eigen KF (`EXP-002`) |
| **L12: Control Systems** | Open vs. closed loop, Bang-Bang + hysteresis, PID + anti-windup | `firmware/include/pid_controller.h` + Bang-Bang baseline + 500 ms timeout watchdog (`EXP-001`) |
| *(Out of Scope v1)* **L8–L10: IMU / INS** | Reference frames (NED/ENU/Body), accel/gyro bias calibration, complementary filter | Deferred to optional v2 I2C IMU mount (see [ADR 002](adr/002-course-aligned-vision-daq.md)) |
