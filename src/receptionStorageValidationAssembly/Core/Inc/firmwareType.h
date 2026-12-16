#ifndef FIRMWARE_TYPES_H
#define FIRMWARE_TYPES_H

#include <stdint.h>

#define MAX_FRAGMENTS 128
#define FRAGMENT_SIZE 128
#define MAX_IMAGE_SIZE (MAX_FRAGMENTS * FRAGMENT_SIZE)
#define PACKETS_STORAGE_SIZE (MAX_FRAGMENTS * (FRAGMENT_SIZE + 1))

typedef struct 
{
  uint32_t imageSize;
  uint16_t totalFragments;
  uint8_t version;
  uint32_t crc;
} FirmwareHeader;

typedef struct
{
  uint8_t activeSlot;
  uint8_t currentVersion;
  uint8_t previousVersion;
  uint32_t currentSize;
  uint32_t previousSize;

  uint8_t version;
  uint32_t imageSize;
  uint16_t totalFragments;
  uint16_t recievedFragments;
  uint32_t crc;
} FirmwareMetadata;

#endif