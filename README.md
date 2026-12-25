# Smart Cardiac Scanning Station

Real-time firmware for an STM32F411RE (Nucleo-F411RE, Cortex-M4F) that reads ECG and PPG sensors, detects heartbeats on the device and rates how far the signal can be trusted.

This is a student project, not a medical device. The SpO2 value is an uncalibrated estimate.

## What it does

- Samples ECG (AD8232) at 1 kHz with timer-triggered ADC and circular DMA
- Detects QRS complexes with a Pan-Tompkins detector (adaptive dual threshold, T-wave discrimination, search-back)
- Runs a second, simpler detector and uses the agreement between the two as a signal-quality index (bSQI)
- Computes heart-rate variability: SDNN, RMSSD, pNN50, and LF/HF with a 512-point FFT (CMSIS-DSP)
- Flags bradycardia, tachycardia, irregular rhythm and lead-off
- Estimates SpO2 from a MAX30102
- Shows a live trace on an SSD1306 OLED and streams CSV telemetry over UART (921600 baud)

## Structure

The ADC interrupt never blocks. It filters the sample, runs the detector and pushes the result into a lock-free ring buffer. Everything slow (UART, I2C, FFT, display) runs in the main loop or by DMA.

| Path | Content |
|---|---|
| `Core/Src/app.c` | acquisition, UART protocol, MAX30102, main loop |
| `Core/Src/pan_tompkins.c` | main QRS detector |
| `Core/Inc/bqrs.h` | second detector for the cross-check |
| `Core/Src/sqi.c` | signal-quality score and BPM gating |
| `Core/Src/hrv.c` | time and frequency domain HRV, rhythm flags |
| `Core/Src/ml.c` | optional 1D-CNN anomaly score, telemetry only |
| `Core/Src/oled_plotter.c` | non-blocking OLED driver |
| `matlab/` | port of the pipeline that replays recordings and checks them against the firmware log |
| `host_tool/` | PyQt5 serial monitor and the offline ML training scripts |

## Build

Open the project in STM32CubeIDE. The X-CUBE-AI runtime and the generated network code are not in this repository because of their license. Open the `.ioc` file, install X-CUBE-AI, select `host_tool/ml/ecg_anomaly_int8.tflite` and generate the code before building.

    cd host_tool
    pip install -r requirements.txt
    python monitor.py --port COM5 --baud 921600

Heart recordings are not included.
