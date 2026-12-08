# STM32-Based Miniature Vehicle Control Unit (VCU)

**Design and Experimental Validation of a Miniature STM32-Based Vehicle Control Unit with PI Motor Speed Control**

A miniature embedded Vehicle Control Unit developed using the **STM32 NUCLEO-F446RE**, featuring redundant accelerator input monitoring, brake override, quadrature encoder-based motor speed measurement, PI motor speed control and MATLAB-based hardware telemetry.

<p align="center">
  <a href="https://youtube.com/shorts/ESxfJGmLBHU">
    <img src="https://img.youtube.com/vi/ESxfJGmLBHU/hqdefault.jpg" width="65%" alt="STM32 Miniature VCU Hardware Demonstration">
  </a>
  <br>
  <b><a href="https://youtube.com/shorts/ESxfJGmLBHU">Watch Hardware Demonstration on YouTube</a></b>
</p>

<p align="center">
  <b>STM32 | Embedded C | Motor Control | PI Controller | MATLAB | Hardware Integration</b>
</p>

---

## 1. Project Overview

This project involves the development of a miniature Vehicle Control Unit (VCU) test bench to demonstrate fundamental embedded vehicle-control functions.

The system uses an STM32 NUCLEO-F446RE as its central controller. It acquires three analog driver-input signals, representing two redundant Accelerator Pedal Position Sensor (APPS) channels and one brake input.

The firmware implements accelerator plausibility checking, brake override, target-speed generation, quadrature encoder-based motor speed measurement and closed-loop PI motor speed control.

A TB6612FNG dual H-bridge motor driver interfaces with an N20 geared DC motor, while a MATLAB-based dashboard communicates with the STM32 over USB serial for real-time telemetry visualization and CSV data logging.

The embedded control and protection logic execute independently on the STM32. MATLAB operates as a host-side monitoring and logging application.

## 2. Project Objectives

- Develop an STM32-based miniature Vehicle Control Unit.
- Acquire redundant accelerator and brake signals using ADC.
- Implement accelerator plausibility checking.
- Implement brake override with priority over propulsion demand.
- Generate motor speed references from accepted accelerator demand.
- Implement quadrature encoder-based motor speed measurement.
- Develop a closed-loop PI motor speed controller.
- Interface with a DC motor using a TB6612FNG motor driver.
- Establish USB serial communication between STM32 and MATLAB.
- Develop a live telemetry dashboard for monitoring and experimental data logging.

## 3. System Architecture

The VCU follows an embedded control architecture in which sensor acquisition, input supervision, motor control and actuator commands are handled locally by the STM32.

### Functional Block Diagram

```text
             DRIVER INPUT EMULATION
        ┌──────────┬──────────┬──────────┐
        │  APPS 1  │  APPS 2  │  BRAKE   │
        └────┬─────┴─────┬────┴────┬─────┘
             │           │         │
             └───────────┼─────────┘
                         │
                         ▼
               STM32 NUCLEO-F446RE
        ┌──────────────────────────────┐
        │       ADC Acquisition        │
        │                              │
        │   APPS Plausibility Check    │
        │                              │
        │       Brake Override         │
        │                              │
        │     Target RPM Generation    │
        │                              │
        │    Quadrature Encoder        │
        │                              │
        │     PI Speed Controller      │
        │                              │
        │       PWM Generation         │
        └──────────────┬───────────────┘
                       │
                       ▼
                 TB6612FNG
                 Motor Driver
                       │
                       ▼
               N20 Geared DC Motor
                       │
                       ▼
                Quadrature Encoder
                       │
                       └──── Feedback

          STM32 ─── USB Serial ─── MATLAB
                                     │
                                     ▼
                              Live Dashboard
                                     │
                                     ▼
                               CSV Logging
```

**Important:** MATLAB does not participate in the real-time motor control feedback loop. The STM32 independently executes the control and protection logic.

## 4. Hardware Implementation

### Hardware Components

| Component | Function |
|---|---|
| STM32 NUCLEO-F446RE | Main embedded controller |
| TB6612FNG | Dual H-bridge motor driver |
| N20 Geared DC Motor | Motor control test load |
| Quadrature Hall Encoder | Motor speed and direction feedback |
| Potentiometers (3) | APPS1, APPS2 and brake input emulation |
| USB Serial | STM32-to-MATLAB communication |

### Hardware Prototype

<p align="center">
  <img src="Hardware/hardware_prototype.jpg" width="90%" alt="STM32 Miniature VCU Hardware Prototype">
</p>

The hardware prototype integrates the STM32 development board, input emulation, supporting electronics and motor-control interface for experimental evaluation.

### STM32 Pin Mapping

| Signal | STM32 Pin | Function |
|---|---|---|
| APPS1 | A0 | Accelerator channel 1 |
| APPS2 | A1 | Accelerator channel 2 |
| Brake | A2 | Brake position input |
| Motor PWM | D12 | TB6612FNG PWM |
| AIN1 | D5 | Motor direction |
| AIN2 | D6 | Motor direction |
| STBY | D3 | Driver standby |
| Encoder A | D10 | Encoder channel A |
| Encoder B | D9 | Encoder channel B |
| Brake LED | D7 | Brake override indication |
| APPS Fault LED | D8 | Accelerator fault indication |

Pin assignments are based on the development firmware. Verify the physical wiring and board pin mapping before reproducing the setup.

## 5. Embedded Firmware

The STM32 firmware implements the main VCU control and protection functions.

### Functional Modules

**1. ADC Acquisition**

- Acquires APPS1, APPS2 and brake analog signals.
- Uses 12-bit ADC readings.
- Converts raw ADC values into percentage representations.

**2. Accelerator Plausibility Checking**

The two accelerator channels are compared to detect disagreement.

The documented development-source threshold is:

- Maximum permitted difference: 10 percentage points.

When the APPS fault state is active, motor output is inhibited.

**3. Brake Override**

The brake input is monitored independently of accelerator demand.

The documented development-source threshold is:

- Brake override activation: 10% brake input.

Brake override takes priority over propulsion demand.

**4. Motor Speed Reference Generation**

Accepted accelerator demand is mapped to a target motor speed, with a configured maximum of 200 RPM.

**5. Quadrature Encoder Decoding**

The encoder provides two digital channels used to determine rotational direction and accumulate signed encoder counts.

**6. PI Motor Speed Control**

The controller calculates the difference between target and measured motor speed.

\[
e(t)=RPM_{target}-RPM_{measured}
\]

The PI controller generates a bounded PWM command based on speed error.

\[
u(t)=K_p e(t)+K_i\int e(t)\,dt
\]

The controller uses encoder feedback to regulate motor speed.

**7. PWM Motor Actuation**

The generated PWM command is sent to the TB6612FNG motor driver.

### Development Firmware Configuration

| Parameter | Development-source setting |
|---|---:|
| Control period | 20 ms |
| Control frequency | 50 Hz |
| Serial baud rate | 115200 |
| Maximum target RPM | 200 |
| APPS disagreement threshold | 10 percentage points |
| Brake override threshold | 10% |
| Throttle deadband | 3% |
| Encoder calibration | 2724 counts/revolution |
| Proportional gain (Kp) | 0.50 |
| Integral gain (Ki) | 0.15 |
| Maximum PWM command | 102 counts |

**Firmware status:** The supplied source is identified as `v2.0-dev`. Its compilation on the hardware is not confirmed in the project report. The PI gains are initial values and have not undergone systematic tuning. These settings describe the development source and should not automatically be attributed to the firmware build that generated the experimental dataset.

## 6. MATLAB Hardware Telemetry Dashboard

A MATLAB-based dashboard was developed to communicate with the STM32 over USB serial.

### Communication Configuration

| Parameter | Configuration |
|---|---|
| Interface | USB Serial |
| Serial Port | COM11 (configurable) |
| Baud Rate | 115200 |
| Dashboard polling interval | 100 ms |
| Rolling plot history | Up to 300 points |

### Dashboard Features

- Live APPS1 position monitoring.
- Live APPS2 position monitoring.
- Brake input monitoring.
- Target motor RPM.
- Measured motor RPM.
- PWM output monitoring.
- Encoder count display.
- Motor operating-state indication.
- Live motor speed response plots.
- Accelerator sensor tracking.
- Brake input versus PWM visualization.
- CSV telemetry logging.

### Dashboard Screenshot

<p align="center">
  <img src="Hardware/telemetry_dashboard.jpg" width="100%" alt="Live VCU Data MATLAB Dashboard">
</p>

The dashboard receives telemetry from the STM32, validates incoming records, updates numerical indicators and plots, and supports recording experimental data in CSV format.

## 7. Experimental Results and Analysis

The project report analyzes a hardware telemetry dataset containing 977 records across 97.6 seconds.

### Dataset Summary

| Parameter | Recorded Value |
|---|---:|
| Number of records | 977 |
| Number of columns | 14 |
| Recording duration | 97.6 seconds |
| Sampling interval | 100 ms |
| Maximum target speed | 200 RPM |
| Maximum measured speed | 113.44 RPM |
| Minimum measured speed | -1.10 RPM |
| Maximum recorded PWM | 93 counts |

### Operating-State Distribution

| Operating State | Samples | Percentage |
|---|---:|---:|
| PID_ACTIVE | 771 | 78.91% |
| APPS_FAULT | 122 | 12.49% |
| BRAKE_OVERRIDE | 65 | 6.65% |
| IDLE | 19 | 1.94% |
| **Total** | **977** | **100%** |

These figures represent recorded samples, not unique fault events.

### Key Experimental Findings

- All 122 recorded APPS fault samples corresponded to zero PWM output.
- All 65 recorded brake override samples corresponded to zero PWM output.
- Maximum target speed reached 200 RPM.
- Maximum measured motor speed was 113.44 RPM.
- Maximum recorded PWM command was 93 counts.
- Mean target speed during PID_ACTIVE records was approximately 143.40 RPM.
- Mean measured speed during PID_ACTIVE records was approximately 76.76 RPM.

The recorded data demonstrate protection-state gating in the analyzed dataset.

However, the substantial difference between target and measured motor speed indicates that full-range speed tracking has not been demonstrated.

The dataset does not establish the exact firmware build used during recording.

## 8. Repository Structure

```text
STM32-Miniature-VCU/
│
├── Data/
│   └── VCU_Hardware_Telemetry.csv
│
├── Documentation/
│   └── MPMC_Project_Report.pdf
│
├── Firmware/
│   └── VCU_Final_Firm.c
│
├── Hardware/
│   ├── hardware_prototype.jpg
│   └── telemetry_dashboard.jpg
│
├── MATLAB/
│   └── VCU_Dashboard.m
│
└── README.md
```

## 9. Running the Project

### STM32 Firmware

1. Open the STM32 firmware source in a compatible Arduino development environment with the required STM32 board support.
2. Select the STM32 NUCLEO-F446RE target.
3. Verify the pin mapping and hardware connections.
4. Compile and upload the firmware.
5. Verify serial telemetry using a serial monitor.

**Note:** The development firmware in this repository is not confirmed as the exact firmware build used for the supplied experimental dataset. Reproduce and validate the build before treating it as a verified hardware configuration.

### MATLAB Dashboard

1. Open MATLAB.
2. Navigate to the `MATLAB` directory.
3. Open `VCU_Dashboard.m`.
4. Verify the STM32 serial COM port.
5. Ensure the baud rate is configured to 115200.
6. Run the dashboard.
7. Connect to the STM32 to view hardware telemetry.
8. Use the CSV logging control to record experimental data.

The documented dashboard defaults to COM11. Change this according to the port assigned by your computer.

## 10. Limitations and Future Improvements

The project establishes a miniature embedded VCU prototype while identifying several areas for further development.

### Current Limitations

- Encoder calibration is provisional and requires repeated multi-revolution verification.
- PI controller gains are initial values and have not undergone systematic tuning.
- Full-range motor speed tracking has not been demonstrated.
- Motor supply voltage, current and mechanical load torque were not recorded.
- The 100 ms telemetry interval does not establish sub-100 ms protection response.
- The development firmware and experimental dataset cannot be conclusively linked to the same firmware build.
- Potentiometers are laboratory input emulators, not automotive pedal sensors.

### Proposed Improvements

- Perform repeated encoder calibration in both rotational directions.
- Tune PI gains using repeatable motor speed tests.
- Conduct controlled speed-step experiments.
- Measure rise time, settling time and steady-state error.
- Integrate motor voltage and current sensing.
- Validate protection response using an oscilloscope or logic analyzer.
- Improve telemetry with firmware build identification and additional measurements.
- Explore CAN communication for future vehicle subsystem integration.

The prototype is an educational laboratory demonstrator. It is not a safety-rated automotive controller and is not intended for installation in a road vehicle.

## 11. Project Documentation

The complete academic project report is available in:

`Documentation/MPMC_Project_Report.pdf`

It includes the literature survey, hardware architecture, STM32 pin mapping, methodology, embedded control implementation, MATLAB dashboard, experimental results, analysis and source-code appendices.

## 12. Project Demonstration

A short hardware demonstration is available on YouTube.

<p align="center">
  <a href="https://youtube.com/shorts/ESxfJGmLBHU">
    <img src="https://img.youtube.com/vi/ESxfJGmLBHU/hqdefault.jpg" width="65%" alt="STM32 Miniature VCU demonstration">
  </a>
  <br>
  <b><a href="https://youtube.com/shorts/ESxfJGmLBHU">Watch the Project Demonstration</a></b>
</p>

## 13. Technologies and Tools

| Domain | Technologies |
|---|---|
| Microcontroller | STM32 NUCLEO-F446RE |
| Firmware | Embedded C / Arduino APIs |
| Motor Control | PI Control, PWM |
| Feedback | Quadrature Encoder |
| Electronics | ADC, GPIO, TB6612FNG |
| Communication | USB Serial |
| Visualization | MATLAB |
| Data Logging | CSV |

---

## Author

**Anusheel Singh**

Electronics and Communication Engineering

GitHub: [AnusheelSingh12](https://github.com/AnusheelSingh12)

---
