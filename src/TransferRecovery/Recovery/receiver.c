#include "receiver.h"
#include "store.h"
#include <string.h>

enum { FLAG = 0x7e, ESC = 0x7d, IMAGE_CRC = 1, VALUE = 5, PREFIX = 9, TRAILER = 4,
       BEGIN = 1, DATA_BLOCK = 2, RESTART = 3, PACKET_UNITS = 0x40 };
static uint8_t frame[PREFIX + BLOCK_BYTES + TRAILER];
static unsigned used;
static bool collecting, escaped;

static uint32_t read32(const uint8_t *p)
{
    uint32_t value;
    memcpy(&value, p, sizeof value); /* STM32 is little-endian. */
    return value;
}

static void reply(UART_HandleTypeDef *port, StoreResult result, bool packet_units)
{
    uint8_t raw[PREFIX + TRAILER], encoded[2 * sizeof raw + 2];
    raw[0] = 0x80U + (uint8_t)result;
    if (packet_units) raw[0] |= PACKET_UNITS;
    memcpy(raw + IMAGE_CRC, frame + IMAGE_CRC, sizeof(uint32_t));
    uint32_t progress = packet_units ? Store_PacketsSaved() : Store_Offset();
    memcpy(raw + VALUE, &progress, sizeof progress);
    uint32_t crc = Recovery_Crc32(raw, PREFIX);
    memcpy(raw + PREFIX, &crc, 4);
    unsigned n = 0;
    encoded[n++] = FLAG;
    for (unsigned i = 0; i < sizeof raw; ++i) {
        uint8_t b = raw[i];
        if (b == FLAG || b == ESC) {
            encoded[n++] = ESC;
            b ^= 0x20;
        }
        encoded[n++] = b;
    }
    encoded[n++] = FLAG;
    HAL_UART_Transmit(port, encoded, n, 200);
}

static void process(UART_HandleTypeDef *port)
{
    if (used < PREFIX + TRAILER) return;
    unsigned body = used - TRAILER;
    if (read32(frame + body) != Recovery_Crc32(frame, body)) return;
    uint32_t image_crc = read32(frame + IMAGE_CRC);
    uint32_t value = read32(frame + VALUE);
    bool packet_units = (frame[0] & PACKET_UNITS) != 0;
    uint8_t command = frame[0] & ~PACKET_UNITS;
    StoreResult result = STORE_INVALID;
    if ((command == BEGIN || command == RESTART) && body == PREFIX)
        result = Store_Begin(image_crc, value, command == RESTART);
    else if (command == DATA_BLOCK) {
        result = packet_units ? Store_SavePacket(image_crc, value, frame + PREFIX, body - PREFIX)
                              : Store_Write(image_crc, value, frame + PREFIX, body - PREFIX);
    }
    if (result == STORE_READY || result == STORE_COMPLETE)
        HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin,
                          result == STORE_COMPLETE ? GPIO_PIN_SET : GPIO_PIN_RESET);
    reply(port, result, packet_units);
}

void Receiver_Init(void)
{
    /* Keep flash reads coherent when reading back freshly programmed words. */
    __HAL_FLASH_DATA_CACHE_DISABLE();
    __HAL_FLASH_DATA_CACHE_RESET();
    Store_Mount();
    collecting = false;
    escaped = false;
    used = 0;
}

void Receiver_Poll(UART_HandleTypeDef *port)
{
    uint8_t b;
    if (HAL_UART_Receive(port, &b, 1, 100) != HAL_OK) {
        /* Discard an unfinished serial frame if the line goes quiet. The
           next opening flag starts a new frame, even after a long outage. */
        if (used || escaped) collecting = false;
        return;
    }
    if (b == FLAG) {
        if (collecting && !escaped && used) process(port);
        used = 0;
        escaped = false;
        collecting = true;
        return;
    }
    if (!collecting) return;
    if (!escaped && b == ESC) { escaped = true; return; }
    if (escaped) { b ^= 0x20; escaped = false; }
    if (used == sizeof frame) { collecting = false; return; }
    frame[used++] = b;
}
