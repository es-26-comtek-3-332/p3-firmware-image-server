# Transfer Recovery test records

The two AC-FR09 logs are from the physical NUCLEO-F401RE on 13 December 2026. The test image was the fixed 13,252-byte copy of FirmwareImageServer.bin with CRC 0xCA9F69AA. Only the local Python and firmware file paths in the recorded command lines have been replaced with portable paths. The timestamps, serial output and results are unchanged.

- **Reboot** — The operator disconnected USB after eight acknowledgements. The board reported eight saved fragments after power was restored and accepted fragments 9 through 26.
- **Contact windows** — The board remained powered. A 0.25 s contact interval followed by a 10 s gap was repeated until the sender confirmed completion in window 15. The elapsed time was 143.555 s including the gaps.

The AC-QR01 log is a separate run of the compiled ARM firmware in Unicorn on 16 December 2026. The source matches commit de31df8. The emulator simulates Flash operations. It retained the first eight fragments, their checkpoints and the previous image immediately after each reset. Retrying fragment 9 erased the previous image in the two interrupted-write cases. Presence means the bytes remain in Flash. The test does not establish that the board can select the previous image for rollback.

To repeat AC-QR01, build the Debug firmware as described in the Transfer Recovery README and run the following command from src/TransferRecovery.

~~~text
python -B tests/check_ac_qr01.py
~~~

The script prints the previous image check for each scenario. A successful script exit alone does not establish that AC-QR01 passed.
