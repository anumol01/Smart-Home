
# 🏠 Smart Home Control System (STM32F405 + FreeRTOS)

## 📖 Overview

The Smart Home Control System is a real-time embedded solution built on the STM32F405 (ARM Cortex-M4), integrating multiple input methods and actuators for fan and light control. It combines keypad authentication, IR remote, Bluetooth, and manual buttons with PWM-based fan speed and LED brightness regulation. Secure access, modular design, and multitasking with FreeRTOS make the system reliable and extensible for modern smart home environments.

## 🔧 Features

🖲️ **Keypad authentication** with per-user 4-digit passcodes (stored in EEPROM)
🌬️ **Fan control** with ON/OFF + PWM speed presets (30/50/80%)
💡 **Light 1 (relay)** ON/OFF switching (active-low relay)
💡 **Light 2 (LED lamp)** brightness control via PWM (10/50/100%)
🎛️ **Manual buttons** for fan and relay light (independent of IR/BT)
📡 **IR remote (NEC)** for fan/light toggle and speed/brightness control
📱 **Bluetooth (HC-05)** commands for fan/light ON/OFF (independent of IR logic)
📟 **16×2 LCD** for real-time mode/status feedback
🔐 **EEPROM-backed PIN storage** for up to 5 users (M95640 over SPI)
🔄 **FreeRTOS** multitasking for keypad login, IR/BT/manual control, and system updates

## 🧰 Hardware Used

* **STM32F405 Development Board**
* **Fan + H-Bridge Driver** (PWM on TIM1 CH2 – PA9, control pins PA11/PA12)
* **Relay Module** for Light 1 (PC2)
* **PWM LED Lamp** for Light 2 (TIM4 CH3 – PB8)
* **IR Receiver (HX1838)** on PC5 with TIM2 for pulse timing
* **HC-05 Bluetooth Module** on USART2 (PA2/PA3)
* **4×4 Matrix Keypad** on PB0–PB7
* **16×2 LCD** (parallel, controlled via `lcd.c`)
* **M95640 SPI EEPROM** on SPI1 (PA5/PA6/PA7 + CS)
* **Status LEDs**: PC8 (Green), PC12 (Red)
* **Manual push-buttons**: Fan (PA15), Light (PB7)

## 🛠️ Software & Tools

* **STM32CubeIDE / Keil uVision** – development & debugging
* **STM32CubeMX** – peripheral configuration
* **FreeRTOS** – multitasking OS kernel
* **Embedded C (HAL drivers + custom modules)**
* **Git** – version control
