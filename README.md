# SOEN-422-Project : Pothole Detection and Sensing System

The complete code is in the [GitHub repository](https://github.com/leonlolleonlol/SOEN-422-Micromobility-Project).  
Demo footage is in the [project Wiki](https://github.com/leonlolleonlol/SOEN-422-Micromobility-Project/wiki).  
The live server is hosted on this [website](https://pothole-server-u98r.onrender.com/)

## Final implementation and device numbering

| Submission tag | Embedded device | Role | Source folder and student ID |
| --- | --- | --- | --- |
| `_FP_Device1` | ESP32-S3 camera board | Captures road images, serves the camera stream, and relays vision detections to the sensing TTGO over ESP-NOW. | [esp32s3CAM](./esp32s3CAM/) — 40282267 |
| `_FP_Device2` | LilyGO T3 V1.6.1 rider display | Receives rider status and pothole warnings over ESP-NOW and shows them on its built-in OLED. | [handlebar](./handlebar/) — 40314332 |
| `_FP_Device3` | Sensing TTGO ESP32 | **Code located in attempt8 folder.** Reads the TFmini-S LiDAR, MPU6050 IMU, and Neo-7M GPS. It combines range and vision evidence, communicates with the server, and sends alerts to Device 2. | [lidar-imu-gps](./lidar-imu-gps/) — 40249421 |
| `_FP_Device4` | Raspberry Pi 4 Model B (RoadPi) | Receives camera images, runs pothole inference, serves a local dashboard, and sends detections to the ESP32-S3 for relay. | [Rasperry Pi 4 model B](<./Rasperry Pi 4 model B/>) — 40282267 |

The [sensing_sender](./sensing_sender/) prototype also runs on Device 3. The [Flask server and web map](./server/) support Device 3 but are not a fifth embedded device. Both folders belong to student 40314332.

### Codebase submission

The submission export uses `<StudentID>_FP_Device<#>_<original filename>.txt`. It preserves the original folder structure and appends `.txt` without removing the existing extension. For example, `CameraWebServer.ino` becomes `40282267_FP_Device1_CameraWebServer.ino.txt`. Binary assets retain their original contents, and Git's internal metadata is excluded.

## Original proposal

**SOEN 422 Final Project Proposal Fall 2026**

Prepared by Leon Kojakian, Viktor Dimitrov, and Basma Ennajimi

## Problem

Micromobility supports short trips and connections to public transit, but its adoption depends partly on safe infrastructure [1]. Connected sensors can help micromobility users and infrastructure operators share safety information [2]. For cyclists and scooter riders in Montreal, potholes can destabilize the vehicle and force sudden manoeuvres. Maintenance teams also need recent, geographically useful evidence to decide where to inspect and repair the road.

Manual reporting requires someone to notice, locate and submit each defect. Our project addresses how to collect repeatable evidence of potential potholes during micromobility trips and share it with other riders and maintenance staff. The design must account for inexpensive sensors, vehicle motion, uncertain GPS positions and intermittent Internet access. The City of Montreal and shared-fleet operators are potential users; no operational partnership is assumed.

## Proposed Solution

We propose a removable sensing module for a bicycle or scooter, an Internet server and a separate handlebar alert unit. A kit TTGO ESP32 reads a downward-facing TFMINI LiDAR and a NEO-7M GPS receiver. It detects sustained increases in range relative to a calibrated road baseline. An auxiliary ESP32-CAM runs a small pothole candidate detector and sends timestamps and confidence scores over ESP-NOW. We will train it on attributed public and team-collected road images and align its viewing region with the LiDAR beam. The TTGO compares observations within a calibrated time window and labels reports by the available evidence: range, vision, or both. Range changes indicate possible depressions; they are not precise pothole-depth measurements.

The sensing TTGO sends event IDs, ride IDs, timestamps, GPS quality and sensor evidence to the server over HTTPS using a phone hotspot. The server rejects duplicate events, groups nearby observations using a radius calibrated against GPS error, and marks a location as corroborated after three distinct rides, with at most one vote per ride. Corroboration increases confidence but does not certify a defect. A Leaflet map displays location, evidence, report count and last observation time.

The server returns acknowledgements and nearby corroborated hazards to the sensing TTGO. Using its current GPS position, the TTGO sends warning commands and connection status to the rider TTGO over ESP-NOW. The latter provides an OLED interface and buzzer. A bounded memory queue retries unacknowledged reports after brief outages. Loss of GPS or connectivity is shown explicitly, and warnings remain advisory.

**Objectives** Demonstrate the full sensing-to-map-to-warning loop; target at least 80% precision and 70% recall in 40 labelled, held-out test passes, including depressions and non-defects; and target map updates within five seconds on a working connection. Test a 60-second Wi-Fi outage and verify that retries create no duplicate map events. These are validation targets, not achieved results.

## Initial Design

```mermaid
flowchart TB
    vision["ESP32-S3 CAM"]
    roadpi["Raspberry Pi 4 Model B (RoadPi)"]
    lidar["TFMINI LiDAR"]
    gps["NEO-7M GPS receiver"]
    imu["MPU6050 IMU"]
    sensing["TTGO sensing node"]
    server["Internet server"]
    rider["TTGO LilyGO rider display (OLED)"]
    webmap["Leaflet web map"]

    vision -->|"LAN: video stream"| roadpi
    roadpi -->|"LAN: vision detections"| vision
    vision -->|"ESP-NOW vision detections"| sensing
    lidar -->|"UART range samples"| sensing
    gps -->|"UART position and time"| sensing
    imu -->|"I2C motion data"| sensing
    sensing -->|"Wi-Fi hotspot and HTTPS reports"| server
    server -->|"Acknowledgements and nearby hazards"| sensing
    sensing -->|"ESP-NOW warnings and status"| rider
    server -->|"HTTPS map data"| webmap
    webmap -->|"HTTPS queries"| server
```

*Figure 1  Functional components, input data, uplink reports and downlink warnings*

The TTGO firmware separates sensor acquisition, event processing and communication using scheduled tasks and queues. The server performs decisions across rides rather than merely storing data. We request approval for the joint three-student system and the auxiliary ESP32-CAM; the kit TTGOs remain essential to sensing and alerts.

## Hardware

| Component and quantity | Function | Source |
| --- | --- | --- |
| 2 TTGO ESP32 boards | Sensing gateway and rider interface | Course kits |
| 1 ESP32-CAM | Local image capture and candidate detection | Lab extras; approval required |
| 1 Rasperry Pi 4 model B | For processing the AI vision detection for potholes | Lab extras; approval required |
| 1 TFMINI LiDAR | Road-distance measurements | Lab extras |
| 1 NEO-7M GPS receiver | Coordinates, time and fix quality | Team supplied |
| 1 buzzer and TTGO displays | Audible warnings and operating status | Kits or lab; verify displays |
| 1 LSM303DLHC optional | Acceleration and magnetic-field logging | Lab extras |
| 2 USB power banks and wiring | Power for sensing assembly and alert unit | Lab extras |
| Mounts and protective housing | Secure attachment and cable protection | Team supplied or lab extras |

Lab items are listed in the supplied inventory [3]. We will request them immediately and verify availability, board variants and electrical compatibility. Borrowing the camera and LiDAR limits purchases to missing GPS or mounting parts.

## Feasibility and Safeguards

The initial prototype covers dry surfaces at walking speed with the sensor beam crossing the test defect. Tilt, shallow or water-filled holes and poor lighting remain limitations. We will calibrate range noise and camera timing, hold out entire test runs, and compare range-only and combined detection.

Secure mounting, USB power banks, per-device authentication and road-facing images processed locally address safety and privacy. Raw images and continuous rider tracks will not be published.

## Team Responsibilities

The project is divided into three contributions: vision, training data and camera firmware; range/GPS acquisition, fusion and report buffering; and server decisions, the map and rider firmware. Basma, Viktor, and Leon will share interface design, integration, testing and demonstration, with each member responsible for demonstrating their embedded contribution.

## Milestones and Demonstration

By November 15, demonstrate the range/GPS/map/alert loop and submit the one-page check-in. Integrate vision by November 23; seek approval for any scope change if it is not viable.

Complete testing, source code and the five-minute video by November 30 at 23:59. Submit three presentation slides by December 1 at noon and demonstrate during the assigned December 1–3 or 8–10 session. Indoor testing uses a physical depression mock-up and clearly labelled replayed GPS data.

## References

[1] R. L. Abduljabbar, S. Liyanage and H. Dia, “The role of micro-mobility in shaping sustainable cities: A systematic literature review,” Transportation Research Part D, vol. 92, 102734, 2021. doi:10.1016/j.trd.2021.102734.

[2] M. Schrapel et al., “First Workshop on Connected Micromobility for Safe and Sustainable Communities,” AutomotiveUI Adjunct, 2024. doi:10.1145/3641308.3677395.

[3] SOEN 422, F2026 Additional Component Inventory, Extra Components sheet. Requirements and dates follow Final Project Guidelines, Fall 2026, and the supplied project rubric.

## External Tools

### Development and firmware

| Tool or library | Use in this project |
| --- | --- |
| [Arduino IDE](https://www.arduino.cc/en/software), [Arduino CLI](https://docs.arduino.cc/arduino-cli/), and [Espressif esptool](https://docs.espressif.com/projects/esptool/en/latest/esp32/) | Building, uploading, and debugging the ESP32 sketches. |
| [Arduino-ESP32](https://github.com/espressif/arduino-esp32) and [ESP-IDF](https://github.com/espressif/esp-idf) | Firmware platform, including Wi-Fi, ESP-NOW, HTTP/HTTPS, UART, I²C (`Wire`), and FreeRTOS tasks and queues. |
| [Espressif CameraWebServer example](https://github.com/espressif/arduino-esp32/tree/master/libraries/ESP32/examples/Camera/CameraWebServer) and [esp32-camera](https://github.com/espressif/esp32-camera) | The camera firmware adapts Espressif’s example for capture, streaming, and the embedded camera UI. See [`esp32s3CAM/`](./esp32s3CAM/). |
| [Adafruit MPU6050](https://github.com/adafruit/Adafruit_MPU6050), [Unified Sensor](https://github.com/adafruit/Adafruit_Sensor), and [BusIO](https://github.com/adafruit/Adafruit_BusIO) | Reading the MPU6050 and supporting sensor and I²C access. |
| [Adafruit GFX](https://github.com/adafruit/Adafruit-GFX-Library) and [Adafruit SSD1306](https://github.com/adafruit/Adafruit_SSD1306) | Rendering rider information on the LilyGO OLED. |
| [TinyGPSPlus](https://github.com/mikalhart/TinyGPSPlus) | Parsing NMEA messages from the Neo-7M and the optional phone GPS source. |
| [ArduinoJson](https://arduinojson.org/) v7 | Building JSON pothole reports and parsing hazard responses. |
| [GPS 2 IP](https://apps.apple.com/app/gps-2-ip/id408625926) | Optional iPhone app that supplies NMEA location data over Wi-Fi. The default configuration uses the Neo-7M instead. |
| [Git](https://git-scm.com/), [GitHub](https://github.com/), [Mermaid](https://mermaid.js.org/), and [OpenAI Codex](https://openai.com/codex/) | Version control and repository hosting, the README architecture diagram, and assistance with portions of the firmware and documentation. |

### Computer vision and model sources

- [OpenCV](https://opencv.org/) and [NumPy](https://numpy.org/) handle image processing and inference on the Raspberry Pi. OpenCV DNN loads the bundled [ONNX](https://onnx.ai/) models; ONNX Runtime is not required by the checked-in inference code.
- [PyTorch](https://pytorch.org/) **2.7.1** is recorded as the exporter in the bundled ONNX model metadata. That metadata also records [ONNX Simplifier](https://github.com/onnxsim/onnxsim) for the compact, detail, and patch models. These are model-preparation tools, not Raspberry Pi runtime dependencies.
- [Espressif ESP-NN](https://github.com/espressif/esp-nn) provides optimized neural-network kernels for the ESP32-S3. The adapted source and Apache 2.0 license are included in [`esp32s3CAM/src/esp_nn/`](./esp32s3CAM/src/esp_nn/).
- The bundled models directory includes notices for [Espressif ESP-Detection](https://github.com/espressif/esp-detection) (AGPL v3) and [TorchVision](https://github.com/pytorch/vision) (BSD 3-Clause): [ESP-Detection notice](<./Rasperry Pi 4 model B/roadpi/models/LICENSE-ESP-Detection.txt>) and [TorchVision notice](<./Rasperry Pi 4 model B/roadpi/models/LICENSE-TorchVision.txt>). The repository does not document a complete training-dataset or upstream-checkpoint inventory for every bundled model.

### Server, map, and online services

- [Python](https://www.python.org/), [Flask](https://flask.palletsprojects.com/), and [Gunicorn](https://gunicorn.org/) support the hazard API. Its [requirements file](./server/requirements.txt) also pins Blinker, Click, ItsDangerous, Jinja2, MarkupSafe, and Werkzeug.
- [Render](https://render.com/) hosts the deployed API. It uses [PostgreSQL](https://www.postgresql.org/) through [Psycopg](https://www.psycopg.org/), with [SQLite](https://www.sqlite.org/) as the local fallback.
- [Leaflet](https://leafletjs.com/) **1.9.4**, loaded from [UNPKG](https://unpkg.com/), renders the web map. Map tiles and map data come from [OpenStreetMap contributors](https://www.openstreetmap.org/copyright). See [`server/map.html`](./server/map.html).
- The sensing TTGO synchronizes report timestamps using the [NTP Pool Project](https://www.ntppool.org/) and the [NIST Internet Time Service](https://www.nist.gov/pml/time-and-frequency-division/time-distribution/internet-time-service-its).
