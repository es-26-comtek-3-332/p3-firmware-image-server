#ifndef RECOVERY_STORE_H
#define RECOVERY_STORE_H
#include <stdbool.h>
#include <stdint.h>

enum { BLOCK_BYTES = 512, IMAGE_LIMIT = 124 * 1024 };
typedef enum {
    STORE_READY, STORE_COMPLETE, STORE_CONFLICT, STORE_OFFSET,
    STORE_INVALID, STORE_IO, STORE_IMAGE_CRC
} StoreResult;

void Store_Mount(void);
uint32_t Store_PacketsSaved(void);
uint32_t Store_Offset(void);
StoreResult Store_Begin(uint32_t image_crc, uint32_t size, bool restart);
StoreResult Store_SavePacket(uint32_t image_crc, uint32_t index,
                             const uint8_t *data, uint32_t length);
StoreResult Store_Write(uint32_t image_crc, uint32_t offset,
                        const uint8_t *data, uint32_t length);
uint32_t Recovery_Crc32(const void *data, uint32_t length);
#endif
