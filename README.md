# Ring Network Cabinet FTU/DTU Tester

A desktop testing workbench for ring-network cabinet (环网柜) FTU/DTU commissioning. It supports ESP32-S3 relay-matrix control, serial barcode scanning, IEC 60870-5-104 related test workflows, telemetry/teleindication/telecontrol checks, CSV reports, and optional local/remote AI-assisted diagnosis.

> This public repository contains a sanitized demo version. Company names, customer-specific model names, internal network addresses, and site-specific COM ports have been replaced with generic examples.

## Features

- PySide6 desktop UI for test station operation.
- ESP32-S3 GPIO / relay matrix bridge with serial communication.
- Barcode scanner support over serial port.
- YX (teleindication), YC (telemetry), and YK (telecontrol) test tables.
- Configurable model pin maps, serial ports, TCP endpoints, and AI endpoint.
- CSV test report export with measured values and PASS/NG status.
- Optional AI diagnosis through an OpenAI-compatible chat endpoint.

## Requirements

- Python 3.10+
- PySide6
- pyserial (optional but recommended for real hardware)

```bash
pip install -r requirements.txt
```

## Run

```bash
python ftu_dtu_tester.py
```

## Configuration

The application creates local JSON configuration files in the working directory:

- `ftu_models_db_v35.json`: model and pin mapping database.
- `ftu_sys_comm_ai_config.json`: serial, TCP, scanner, and AI settings.

Do not commit real API keys, customer model tables, device serial numbers, or site reports.

## Hardware Notes

The default COM ports and IP addresses in this repository are placeholders. Replace them in the application settings or in the generated JSON configuration for your own bench.

The ESP32 pin map in `ESP32_PIN_BASE_MAP` is an example mapping. Adjust it to match your PCB wiring before connecting real relays or measurement circuits.

## Safety

This software is intended for laboratory and commissioning use. Verify wiring, voltage levels, isolation, and interlocks before connecting to energized equipment.
