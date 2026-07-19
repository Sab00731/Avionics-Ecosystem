# Mach-V Avionics Ecosystem: ESP32 Flight Computer

> An integrated real-time embedded ecosystem featuring a deterministic ESP32 flight computer driven by FreeRTOS, backed by an offline Python analytics pipeline for structural trajectory profiling.

---

## System Architecture & Firmware Design

The core flight computer firmware is architected on top of the **FreeRTOS** kernel to ensure strictly deterministic execution paths during chaotic high-G launch environments. 

### Real-Time Multitasking (FreeRTOS)
The system decomposes flight management into discrete, prioritized tasks running concurrently:
*   **Sensor Ingestion Task (High Priority):** Handles non-blocking execution cycles fetching data from the **MPU6050 (IMU)** and **BMP280 (Barometer)** synchronously over a shared `I2C` bus.
*   **Logging Task (Medium Priority):** Manages high-frequency data streaming to an onboard **SD Card** module via the `SPI` bus utilizing a thread-safe circular buffer framework to eliminate write-latency bottlenecks.
*   **System Health Task (Highest Priority):** Runs continuous, low-overhead heartbeats monitoring system exceptions.

### Fail-Safes & Hardened Safeguards
*   **Bus Isolation:** Implements automatic recovery subroutines that dynamically reset the `I2C` line configurations upon detecting mid-flight transient noise or sensor drops.
*   **Data Integrity:** Features strict state machines that enforce complete buffer flushing and clean file closures immediately upon zero-G/apogee detection to completely eliminate flight log corruption.

---

## Post-Flight Analytics Suite

Located in the `/analytics` directory, the Python engine acts as the structural validation layer for the physical vehicle:
*   **Profile Extraction:** Automatically parses raw telemetry strings from flight logs to reconstruct accurate **altitude, velocity, and acceleration matrices**.
*   **Dynamic Modeling:** Leverages `SciPy` and `NumPy` libraries to clean noise spikes via digital filtering (e.g., Kalman or moving-average steps) and outputs matplotlib trajectory distributions to confirm actual vs. simulated aerodynamic flight boundaries.
