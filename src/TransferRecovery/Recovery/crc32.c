#include "store.h"
#include "stm32f4xx_hal.h"
#include <string.h>

/* The F401 CRC peripheral processes 32-bit words MSB first, with polynomial
   0x04C11DB7, initial value 0xFFFFFFFF, no reflection and no final XOR.
   The receiver is single-threaded and owns the peripheral during each call. */
uint32_t Recovery_Crc32(const void *data, uint32_t length)
{
    const uint8_t *bytes = data;
    __HAL_RCC_CRC_CLK_ENABLE();
    CRC->CR = CRC_CR_RESET;

    /* Frame payloads can be unaligned. The final partial word is zero-padded
       even when the remaining bytes in erased flash read as 0xFF. */
    while (length >= sizeof(uint32_t)) {
        uint32_t word;
        memcpy(&word, bytes, sizeof word);
        CRC->DR = word;
        bytes += sizeof word;
        length -= sizeof word;
    }
    if (length) {
        uint32_t word = 0;
        memcpy(&word, bytes, length);
        CRC->DR = word;
    }
    return CRC->DR;
}
