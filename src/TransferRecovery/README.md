# Transfer Recovery

This standalone NUCLEO-F401RE project implements AC-FR09. A Python sender transfers one image over USART2 using the ST-LINK virtual serial port. The board saves fragments of up to 512 bytes in order. When the sender reconnects, it asks for the number of fragments already stored. If the board reports eight, the sender starts with fragment nine.

Open this directory (`src/TransferRecovery`) as a separate project in VS Code. The original CubeMX project name is `FirmwareImageServer`, so the build keeps that name. This prototype uses its own serial protocol and flash layout.

## Build and test

Run the following commands from `src/TransferRecovery`. Use a terminal with CMake 3.22 or later, Ninja and the Arm GNU toolchain on PATH. To reproduce all tests, use STM32Cube GNU Tools for STM32 `15.3.1+st.1`. Other compiler versions may produce a different firmware binary and prevent the AC-QR01 emulator test from running. Use a Python environment with the dependencies in this directory.

```powershell
python -m pip install -r requirements.txt
cmake --preset Debug
cmake --build --preset Debug
python -B tests/test_recovery.py -v
python tools/run_hardware_tests.py --info
```

The automated tests use the compiled Debug ELF in Unicorn with simulated CRC, flash and serial hardware. The last command prints the test file details without opening a serial port.

## AC-FR09 hardware tests

1. Program the board with `build/Debug/FirmwareImageServer.elf` using ST-LINK, or copy `build/Debug/FirmwareImageServer.bin` to the Nucleo's USB drive. Let it run. Close any serial monitor and use USB as the only power source.
2. Run the command below, replacing `COM3` if needed. Each test starts a new upload and replaces the previous transfer in the storage area.
3. For the reboot test, wait for the prompt after eight acknowledgments. Unplug USB, press Enter, reconnect USB, wait for the serial port and press Enter again. Expect eight saved fragments and reception to resume at fragment nine.
4. The contact-window test starts automatically. Leave USB connected. The sender uses 0.25 seconds of contact followed by 10 seconds out of contact. The number of windows depends on timing. The runner records both results in `runs/<timestamp>/`.

```powershell
python tools/run_hardware_tests.py --port COM3
```

The fixed input is `tests/fixtures/FirmwareImageServer.bin`, a 13,252-byte copy of the Transfer Recovery firmware with 26 fragments and CRC-32/MPEG-2 `0xCA9F69AA`. The receiver stores the uploaded copy as data. Rebuilding the receiver leaves this input unchanged. The runner calculates the size, count and CRC for each run.

## Supplementary AC-QR01 check

```powershell
python -B tests/check_ac_qr01.py
```

This separate emulator check uses `tools/led-controller.bin` as a previous completed image and the fixed Transfer Recovery image as the new upload. It checks the reference build against the fixed binary before simulating resets. A different toolchain can produce a different binary and fail that precondition.

The spare sector is used for recovery. Retrying a partially programmed fragment can erase a previously completed image in that sector. This prototype does not guarantee retention of two firmware versions.

## Recorded acceptance test results

| Test | Result | Observation |
|---|---|---|
| AC-FR09 – Reboot recovery | Pass | All eight fragments were retained after power loss. Reception resumed from fragment nine and all 26 fragments were verified. |
| AC-FR09 – Contact windows | Pass | The complete image was verified across 15 contact windows in 143.555 seconds, including communication gaps. |
| AC-QR01 – Operational reliability | Partial pass | Transfer progress was recovered in all three scenarios. The previous firmware image was lost in two interrupted-write scenarios. |

The AC-FR09 tests were performed on a physical NUCLEO-F401RE.
The AC-QR01 test was performed using the Unicorn ARM emulator
with simulated Flash operations.

### Test logs

- [Reboot recovery](tests/results/AC-FR09-test-1-reboot.txt)
- [Satellite contact windows](tests/results/AC-FR09-test-2-windows.txt)
- [Operational reliability](tests/results/AC-QR01-emulator-results.txt)

The AC-QR01 script can finish successfully even when the previous
firmware image is lost. The previous-image checks in the output
must therefore be inspected when evaluating the acceptance criterion.

## Code map

- `Core/Src/main.c` initializes the receiver and polls USART2.
- `Recovery/receiver.c` checks incoming frames and sends acknowledgments.
- `Recovery/store.c` saves checkpoints and restores progress. Start with `Store_SavePacket`, `Store_Mount` and `restore_progress`.
- `Recovery/crc32.c` and `Recovery/nv.c` handle CRC calculations and flash access.
- `Recovery/receiver_flash.ld` reserves Flash sectors 6 and 7 for AC-FR09.
- `tools/send_image.py` implements the PC sender. `tools/run_hardware_tests.py` runs the two hardware tests.
- `Core`, `Drivers`, `cmake`, the startup file and the CubeMX configuration provide the target and build support. The driver license files are included.