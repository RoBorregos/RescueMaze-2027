# OpenMV Vision

## Overview

This folder contains the OpenMV vision system for detecting victims in Rescue
Maze. The camera detects face victims and targets with colored rings.

The system processes camera images and sends detection results through UART. The
result indicates the number of rescue kits and whether a target reading is
confirmed or provisional.

## Setup

Copy the Python files from this folder to `/flash/vision` on the OpenMV. Keep
the files together so the vision program can import its modules.

Connect the camera and open `/flash/main.py` in OpenMV IDE. Run that file to
start the vision program. The main file in `/flash` starts the program in
`/flash/vision`.

## Vision System

### Face Detection

The camera detects faces and classifies them as `HAPPY`, `NEUTRAL`, or `SAD`.
Several consecutive detections with the same label are required before the
result is reported.

### Target Detection

The camera searches for targets, reads the colors of their rings, and adds their
values. The total determines the number of kits. The system uses several
readings to confirm the result and can also report a provisional reading.

## Configuration

The settings are defined in `config.py`. The main options include:

- Camera frame rate, rotation, brightness, exposure, and gain.
- Face scan interval and the number of consecutive detections required.
- Target search intervals, color thresholds, and confirmation settings.
- Overlays and messages in OpenMV IDE.
- UART baud rate and the maximum number of pending messages.

## UART Communication

The vision system uses UART communication at 115200 baud. The configured pins
are P1 for TX and P0 for RX. Each report contains a decimal code followed by a
newline (`\n`).

| Code | Reading | Kits |
| :---: | :---: | :---: |
| 0 | Confirmed | 0 |
| 1 | Confirmed | 1 |
| 2 | Confirmed | 2 |
| 3 | Provisional target | 0 |
| 4 | Provisional target | 1 |
| 5 | Provisional target | 2 |

For faces, `HAPPY`, `NEUTRAL`, and `SAD` correspond to 0, 1, and 2 kits. Target
totals outside 0 to 2 are not sent. Confirmed messages contain the kit count but
do not indicate whether the detection was a face or a target.

If the pending queue fills, the oldest message that has not started sending is
discarded. A partially sent message is completed before later messages.

## Files

- `main.py`: initializes the camera and runs detection and reporting.
- `config.py`: contains the vision and communication settings.
- `smiley_detection.py`: detects and classifies faces.
- `target_outline.py`: searches for target outlines.
- `target_color.py`: classifies colors and reads target rings.
- `target_confirm.py`: confirms target readings and draws the target overlay.
- `communication.py`: formats and sends reports over UART.

## Requirements

- OpenMV camera.
- OpenMV IDE.
- A UART receiver, when communication is enabled.
