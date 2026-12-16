
#ifndef FLASH_STORAGE_H
#define FLASH_STORAGE_H

#include "firmwareType.h"

void StoreHeaderToFlash(const FirmwareHeader *header);

void LoadHeaderFromFlash(FirmwareHeader *header);

void SaveFragmentToFlash(const char packet[MAX_FRAGMENTS][FRAGMENT_SIZE + 1],
                        const uint8_t packets_recieved[MAX_FRAGMENTS],
                        const uint32_t fragmentCRC[MAX_FRAGMENTS],
                        uint16_t total_packets);

void LoadFragmentsFromFlash(
    char packet[MAX_FRAGMENTS][FRAGMENT_SIZE + 1],
    uint8_t packets_recieved[MAX_FRAGMENTS],
    uint32_t fragmentCRC[MAX_FRAGMENTS],
    uint16_t *total_packets
);

void StoreMetaDataToFlash(const FirmwareMetadata *metadata);

void LoadMetaDataFromFlash(FirmwareMetadata * metadata);

void StoreFirmwareImage(const char *firmwareImage);

#endif