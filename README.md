# Firmware Image Server for AAUSAT6

This repository contains the proof of concept developed by COMTEK3, Group 332, as part of the P3 semester project at Aalborg University during the autumn semester of 2026.

The project investigates how firmware images can be received, stored and verified on board AAUSAT6 despite communication interruptions, unexpected reboots and memory corruption.

## Repository structure

The proof of concept consists of three independently developed and tested implementations.

| Folder | Description |
|--------|-------------|
| [receptionStorageValidationAssembly](src/receptionStorageValidationAssembly) | Receives and stores firmware fragments, checks image completeness, assembles firmware images and provides image status and deletion functionality. |
| [TransferRecovery](src/TransferRecovery) | Preserves transfer progress in flash memory and allows interrupted uploads to resume after a reboot or across multiple contact windows. |
| [IntegrityStuff](src/IntegrityStuff) | Uses Cyclic Redundancy Check (CRC) to detect memory corruption and Triple Modular Redundancy (TMR) to correct recoverable errors. |

The integrity implementation contains separate projects for whole-image protection (`FirmwareMonitor`), fragment protection (`fragment_tmr_fix`) and fault-injection testing (`TEST`).

## Development and testing

The implementations were written in C using STM32CubeMX, Visual Studio Code and CMake. Python was used for firmware transmission and automated testing.

Each implementation must be built and tested separately. The three implementations were not integrated into a complete Firmware Image Server.

Instructions and recorded test results for Transfer Recovery are available in its [README](src/TransferRecovery/README.md).
