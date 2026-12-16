#include "nv.h"
#include "stm32f4xx_hal.h"
#include <string.h>

bool Nv_Erase(const void *bank)
{
    if (bank != __recovery_a && bank != __recovery_b) return false;
    FLASH_EraseInitTypeDef erase = {
        .TypeErase = FLASH_TYPEERASE_SECTORS,
        .VoltageRange = FLASH_VOLTAGE_RANGE_3, /* Nucleo operates at 3.3 V. */
        .Sector = bank == __recovery_a ? FLASH_SECTOR_6 : FLASH_SECTOR_7,
        .NbSectors = 1
    };
    uint32_t sectorError;
    if (HAL_FLASH_Unlock() != HAL_OK) return false;
    HAL_StatusTypeDef status = HAL_FLASHEx_Erase(&erase, &sectorError);
    HAL_FLASH_Lock();
    return status == HAL_OK;
}

bool Nv_Write(const void *destination, const void *source, uint32_t bytes)
{
    uintptr_t address = (uintptr_t)destination;
    uintptr_t end = (uintptr_t)__recovery_b + 128U * 1024U;
    if (address < (uintptr_t)__recovery_a || address >= end ||
        (address & 3U) || bytes > end - address) return false;
    const uint8_t *src = source;
    if (HAL_FLASH_Unlock() != HAL_OK) return false;
    bool ok = true;
    while (bytes && ok) {
        uint32_t word = UINT32_MAX;
        uint32_t n = bytes < 4U ? bytes : 4U;
        memcpy(&word, src, n);
        if (word != UINT32_MAX)
            ok = HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, address, word) == HAL_OK;
        ok = ok && *(volatile const uint32_t *)address == word;
        bytes -= n;
        src += n;
        address += 4U;
    }
    HAL_FLASH_Lock();
    return ok;
}
