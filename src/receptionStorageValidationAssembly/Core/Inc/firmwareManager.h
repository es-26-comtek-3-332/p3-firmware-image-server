#ifndef FIRMWARE_MANAGER_H
#define FIRMWARE_MANAGER_H

#include "firmwareType.h"

uint8_t ValidateImage(const FirmwareHeader *header, const uint8_t packets_recieved[MAX_FRAGMENTS]);

void AssembleFirmwareImage(
    const char packet[MAX_FRAGMENTS][FRAGMENT_SIZE + 1],
    uint16_t total_packets,
    char firmwareImage[MAX_IMAGE_SIZE + 1]);

#endif