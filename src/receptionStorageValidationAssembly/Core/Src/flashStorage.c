
#include "flashStorage.h"
#include "modtage.h"
#include "main.h"
#include "stm32f4xx_hal_flash.h"
#include "stm32f4xx_hal_flash_ex.h"
#include <string.h>

void StoreHeaderToFlash(const FirmwareHeader *header)
{
  FLASH_EraseInitTypeDef eraseInit;

  uint32_t sectorError;

  eraseInit.TypeErase = FLASH_TYPEERASE_SECTORS;
  eraseInit.VoltageRange = FLASH_VOLTAGE_RANGE_3;
  eraseInit.Sector = FLASH_SECTOR_5;
  eraseInit.NbSectors = 1;

  uint32_t address = 0x08020000;

  HAL_FLASH_Unlock();

  HAL_FLASHEx_Erase(&eraseInit, &sectorError);

  for (int i = 0; i < sizeof(FirmwareHeader); i++)
  {
    HAL_FLASH_Program(FLASH_TYPEPROGRAM_BYTE, address + i, ((uint8_t*)header)[i]);
  }
  
  HAL_FLASH_Lock();
}

void LoadHeaderFromFlash(FirmwareHeader *header)
{
  uint32_t address = 0x08020000;

  for (int i = 0; i < sizeof(FirmwareHeader); i++)
  {
    ((uint8_t*)header)[i] = *(uint8_t*)(address + i);
  }
  
}

void SaveFragmentToFlash(
    const char packet[MAX_FRAGMENTS][FRAGMENT_SIZE + 1],
    const uint8_t packets_recieved[MAX_FRAGMENTS],
    const uint32_t fragmentCRC[MAX_FRAGMENTS],
    uint16_t total_packets
    )
{
  FLASH_EraseInitTypeDef eraseInit;

  uint32_t sectorError;

  eraseInit.TypeErase = FLASH_TYPEERASE_SECTORS;
  eraseInit.VoltageRange = FLASH_VOLTAGE_RANGE_3;
  eraseInit.Sector = FLASH_SECTOR_7;
  eraseInit.NbSectors = 1;

  uint32_t address = 0x08060000;

  HAL_FLASH_Unlock();

  HAL_FLASHEx_Erase(&eraseInit, &sectorError);

  for (int i = 0; i < PACKETS_STORAGE_SIZE; i++)
  {
    HAL_FLASH_Program(FLASH_TYPEPROGRAM_BYTE, address + i, ((uint8_t*)packet)[i]);
  } 

  address += PACKETS_STORAGE_SIZE;

  for (int i = 0; i < MAX_FRAGMENTS; i++)
  {
    HAL_FLASH_Program(FLASH_TYPEPROGRAM_BYTE, address + i, packets_recieved[i]);
  }
  
  address += MAX_FRAGMENTS;

  for (int i = 0; i < MAX_FRAGMENTS; i++)
  {
    for (int j = 0; j < sizeof(uint32_t); j++)
    {
      HAL_FLASH_Program(FLASH_TYPEPROGRAM_BYTE, address++, ((uint8_t*)&fragmentCRC[i])[j]);
    }
  }

  HAL_FLASH_Program(FLASH_TYPEPROGRAM_BYTE, address, total_packets);

  HAL_FLASH_Lock();
}

void LoadFragmentsFromFlash(
    char packet[MAX_FRAGMENTS][FRAGMENT_SIZE + 1],
    uint8_t packets_recieved[MAX_FRAGMENTS],
    uint32_t fragmentCRC[MAX_FRAGMENTS],
    uint16_t *total_packets)
{
  uint32_t address = 0x08060000;

  for (int i = 0; i < PACKETS_STORAGE_SIZE; i++)
  {
    ((uint8_t*)packet)[i] = *(uint8_t*)(address + i);
  }

  address += PACKETS_STORAGE_SIZE;

  for (int i = 0; i < MAX_FRAGMENTS; i++)
  {
    packets_recieved[i] = *(uint8_t*)(address + i);
  }
  
  address += MAX_FRAGMENTS;

  for (int i = 0; i < MAX_FRAGMENTS; i++)
  {
    for (int j = 0; j < sizeof(uint32_t); j++)
    {
      ((uint8_t*)&fragmentCRC[i])[j] = *(uint8_t*)address;
      address++;
    }
  }
  
  *total_packets = *(uint8_t*)address;
  
  if (*total_packets == 0xFF || *total_packets > MAX_FRAGMENTS)
  {
    *total_packets = 0;
  } 
}

void StoreMetaDataToFlash(const FirmwareMetadata *metadata)
{
  uint32_t address = 0x08020000 + sizeof(FirmwareHeader);

  HAL_FLASH_Unlock();

  for (int i = 0; i < sizeof(FirmwareMetadata); i++)
  {
    HAL_FLASH_Program(FLASH_TYPEPROGRAM_BYTE, address + i, ((const uint8_t*)metadata)[i]);
  }
  
  HAL_FLASH_Lock();
}

void LoadMetaDataFromFlash(FirmwareMetadata *metadata)
{
  uint32_t address = 0x08020000 + sizeof(FirmwareHeader);

  for (int i = 0; i < sizeof(FirmwareMetadata); i++)
  {
    ((uint8_t*)metadata)[i] = *(uint8_t*)(address + i);
  }
  
}

void StoreFirmwareImage(const char *firmwareImage)
{
    FLASH_EraseInitTypeDef eraseInit;
    uint32_t sectorError;

    eraseInit.TypeErase = FLASH_TYPEERASE_SECTORS;
    eraseInit.VoltageRange = FLASH_VOLTAGE_RANGE_3;
    eraseInit.Sector = FLASH_SECTOR_6;
    eraseInit.NbSectors = 1;

    uint32_t address = 0x08040000;

    HAL_FLASH_Unlock();

    HAL_FLASHEx_Erase(&eraseInit, &sectorError);

    for (size_t i = 0; i < strlen(firmwareImage) + 1; i++)
    {
        HAL_FLASH_Program(
            FLASH_TYPEPROGRAM_BYTE,
            address + i,
            (uint8_t)firmwareImage[i]
        );
    }

    HAL_FLASH_Lock();
}

