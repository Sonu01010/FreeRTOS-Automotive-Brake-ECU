# Deterministic FreeRTOS Automotive Brake ECU & CAN Task Scheduler Simulator

![FreeRTOS Brake ECU Demo](preview.png)

A real-time **Embedded C (`C11`)** Automotive Brake ECU simulator built on the official **FreeRTOS Kernel (`GCC_POSIX` port, 1kHz tick)** featuring priority-preemptive scheduling, **Queue**, **Binary Semaphore**, **Mutex (Priority Inheritance)**, and **CAN `0x101` E2E safety validation**.

## Task Architecture

    CAN Producer (P4) / vcan0 --> [xCanRxQueue] --> T1: CAN Decode & E2E Check (High P3)
                                                         |-- xBrakeSem (Binary Semaphore) --> T2: Speed/Kinematics (Med P2)
                                                         |-- xStateMutex (Mutex Lock) ------> T2 & T3: Diagnostics (Low P1)

## FreeRTOS Primitives & Safety Features
- **Task 1 (`T1_CAN_DEC`, Priority 3 - High):** Decodes `0x101` 8-byte CAN brake frames, validates **XOR Checksum (Byte 7)** and **4-bit Rolling Alive Counter (Byte 6)**, rejects corrupted/stale frames (fail-safe), and triggers `xBrakeSem` on emergency braking.
- **Task 2 (`T2_VEH_CTRL`, Priority 2 - Medium):** Deterministic `50 ms` period (`vTaskDelayUntil`) processing longitudinal vehicle kinematics (`-9.0 m/s^2` deceleration under AEB) with `xStateMutex` protection.
- **Task 3 (`T3_ECU_DIAG`, Priority 1 - Low):** Live telemetry dashboard reporting active drive/fault phase, CAN hex payload, speed/brake bars, `xPortGetFreeHeapSize()`, and `uxTaskGetStackHighWaterMark()`.
- **Dual Input Modes:** Built-in 5-phase automotive test cycle (Cruise -> AEB -> CRC Fault -> Alive Counter Freeze -> Recovery) **and** live Linux SocketCAN (`--vcan0`) integration with Project 2 (`ROS2-Autonomous-AEB-SocketCAN`).

## Demo Video
> **[Watch Full Demo Video](https://drive.google.com/file/d/1wECAYn6NdkODwOaeDBX7P8q5vF3TXFTs/view?usp=sharing)**

## Tech Stack
`Embedded C (C11)` | `FreeRTOS Kernel (V11, GCC_POSIX)` | `CMake` | `Linux SocketCAN (vcan0)` | `ISO 26262 E2E (XOR + Alive Counter)`

## Build & Run (Ubuntu / WSL2)

    git clone --depth 1 https://github.com/FreeRTOS/FreeRTOS-Kernel.git
    cmake -B build -S .
    cmake --build build -j
    ./build/brake_ecu           # Auto 5-phase drive & fault cycle
    ./build/brake_ecu --vcan0   # Live CAN 0x101 feed from ROS2 Project 2
