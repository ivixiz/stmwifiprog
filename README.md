# ESP32-C6 + STM32G474 Wi-Fi Programmer

This repository combines two projects:

* esprust — firmware for the ESP32-C6 that acts as a Wi-Fi bridge, web interface, and intermediary between a phone/computer and the STM32.
* stmencoled — firmware for the STM32G474 that receives commands over UART, controls the bootloader mode, and can program flash over UART through the bootloader.

Together, they allow programming the STM32 over Wi-Fi without manually connecting a USB-UART adapter and without direct wired access from the computer to the STM32.

## How It Works

1. The ESP32-C6 creates an access point or connects to an existing Wi-Fi network.
2. Through the web interface on the ESP32, you can set the Wi-Fi SSID/password and upload binary firmware for the STM32.
3. The ESP32 sends commands and data to the STM32 over UART.
4. The STM32 enters the UART bootloader and writes the firmware to flash.

## Connection Between the Boards

Minimal wiring diagram:

* ESP32-C6 3V3 -> STM32 3V3
* ESP32-C6 GND -> STM32 GND
* ESP32-C6 GPIO16 (TX) -> STM32 PA10 (USART1 RX)
* ESP32-C6 GPIO17 (RX) -> STM32 PA9 (USART1 TX)

Additionally, if you are programming the STM32 through ST-Link for the first time, you can use SWD for the initial firmware upload. For later updates over Wi-Fi, the UART connection between the ESP32-C6 and the STM32 is enough.

## Pins and the Role of Each Project

### esprust

* Runs on the ESP32-C6.
* Provides a web page for configuring Wi-Fi and uploading `.bin` firmware.
* Exchanges data with the STM32 over UART.

### stmencoled

* Runs on the STM32G474.
* Listens to UART commands from the ESP32.
* Supports UART bootloader mode and firmware writing to flash.

## Quick Start

1. Build the firmware for the ESP32-C6 from the esprust directory.
2. Build the firmware for the STM32G474 from the stmencoled directory.
3. Connect the ESP32-C6 to the STM32 over UART according to the wiring diagram above.
4. Upload the firmware to the ESP32-C6 and open the web interface.
5. Configure Wi-Fi and upload the firmware for the STM32 through the upload page.
