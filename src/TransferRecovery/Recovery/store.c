#include "store.h"
#include "nv.h"
#include <stddef.h>
#include <string.h>

enum { MAX_PACKETS = IMAGE_LIMIT / BLOCK_BYTES };
/* Separate format from the old 32-byte identifier and reflected CRC. */
#define HEADER_SEAL UINT32_C(0x43524331)

typedef struct {
    uint32_t generation, size, image_crc;
    uint32_t checksum, seal;
} Header;

typedef struct {
    uint32_t checksum;
    uint32_t packets_saved;  /* Written last. Packet zero commits the count 1. */
} Checkpoint;

typedef struct {
    union { Header header; uint8_t header_area[64]; };
    union { Checkpoint progress[MAX_PACKETS]; uint8_t progress_area[4096 - 64]; };
    uint8_t image[IMAGE_LIMIT];
} FlashBank;

_Static_assert(offsetof(FlashBank, progress) == 64, "Checkpoint layout changed");
_Static_assert(offsetof(FlashBank, image) == 4096, "Image layout changed");
_Static_assert(sizeof(FlashBank) == 128 * 1024, "Must fit one flash sector");
#define BANK_A ((const FlashBank *)(const void *)__recovery_a)
#define BANK_B ((const FlashBank *)(const void *)__recovery_b)

static const FlashBank *active;
static uint32_t packets_saved;

uint32_t Store_PacketsSaved(void) { return packets_saved; }

static uint32_t packet_offset(uint32_t index)
{
    uint32_t offset = index * BLOCK_BYTES;
    return offset < active->header.size ? offset : active->header.size;
}

uint32_t Store_Offset(void) { return active ? packet_offset(packets_saved) : 0; }

static bool valid_header(const Header *h)
{
    return h->seal == HEADER_SEAL && h->size > 0 && h->size <= IMAGE_LIMIT &&
           h->checksum == Recovery_Crc32(h, offsetof(Header, checksum));
}

/* Read every commit marker from flash. Data already verified during this boot
   can be skipped, keeping the handshake short even late in a transfer. */
static void restore_progress(uint32_t verified_packets)
{
    packets_saved = 0;
    if (!active) return;

    while (Store_Offset() < active->header.size) {
        const Checkpoint *entry = &active->progress[packets_saved];
        uint32_t next_count = packets_saved + 1U;
        if (entry->packets_saved != next_count) break;
        if (packets_saved >= verified_packets) {
            uint32_t start = Store_Offset();
            uint32_t length = packet_offset(next_count) - start;
            if (entry->checksum != Recovery_Crc32(&active->image[start], length)) break;
        }
        packets_saved = next_count;
    }
}

void Store_Mount(void)
{
    active = valid_header(&BANK_A->header) ? BANK_A : NULL;
    if (valid_header(&BANK_B->header) &&
        (!active || (int32_t)(BANK_B->header.generation - active->header.generation) > 0))
        active = BANK_B;
    restore_progress(0);
}

static bool blank(const void *data, uint32_t length)
{
    const uint8_t *bytes = data;
    while (length--) if (*bytes++ != 0xff) return false;
    return true;
}

/* A reset during erase/copy must leave the previous progress readable.
   The header seal is the last word programmed in the spare sector. */
static bool prepare_bank(uint32_t image_crc, uint32_t size, uint32_t keep_packets)
{
    const FlashBank *next = active == BANK_A ? BANK_B : BANK_A;
    Header header = {.generation = active ? active->header.generation + 1U : 1U,
                     .size = size, .image_crc = image_crc, .seal = HEADER_SEAL};
    header.checksum = Recovery_Crc32(&header, offsetof(Header, checksum));
    if (!Nv_Erase(next) || !blank(next, sizeof *next)) return false;
    if (keep_packets &&
        (!Nv_Write(next->image, active->image, packet_offset(keep_packets)) ||
         !Nv_Write(next->progress, active->progress, keep_packets * sizeof(Checkpoint)))) return false;
    if (!Nv_Write(&next->header, &header, sizeof header)) return false;
    active = next;
    packets_saved = keep_packets;
    return true;
}

static StoreResult progress_status(void)
{
    return Store_Offset() == active->header.size ? STORE_COMPLETE : STORE_READY;
}

StoreResult Store_Begin(uint32_t image_crc, uint32_t size, bool restart)
{
    if (!size || size > IMAGE_LIMIT) return STORE_INVALID;
    if (active && !restart) {
        restore_progress(packets_saved);
        if (size == active->header.size && active->header.image_crc == image_crc)
            return progress_status();
        if (progress_status() != STORE_COMPLETE) return STORE_CONFLICT;
    }
    return prepare_bank(image_crc, size, 0) ? STORE_READY : STORE_IO;
}

StoreResult Store_SavePacket(uint32_t image_crc, uint32_t index,
                             const uint8_t *data, uint32_t length)
{
    if (!active || active->header.image_crc != image_crc) return STORE_CONFLICT;
    if (index >= MAX_PACKETS || index * BLOCK_BYTES >= active->header.size) return STORE_INVALID;
    uint32_t start = packet_offset(index);
    if (length != packet_offset(index + 1U) - start) return STORE_INVALID;
    if (index < packets_saved && memcmp(&active->image[start], data, length) == 0)
        return progress_status(); /* Repeated packet after a lost acknowledgment. */
    if (index != packets_saved) return STORE_OFFSET;

    /* A partially written packet needs clean flash before we can retry it. */
    if (!blank(&active->image[start], BLOCK_BYTES) ||
        !blank(&active->progress[index], sizeof(Checkpoint))) {
        if (!prepare_bank(active->header.image_crc, active->header.size, packets_saved)) return STORE_IO;
    }
    if (!Nv_Write(&active->image[start], data, length)) return STORE_IO;
    /* Commit the final checkpoint only after checking the exact image bytes in flash. */
    if (start + length == active->header.size &&
        Recovery_Crc32(active->image, active->header.size) != active->header.image_crc)
        return STORE_IMAGE_CRC;
    Checkpoint entry = {.checksum = Recovery_Crc32(data, length), .packets_saved = index + 1U};
    if (!Nv_Write(&active->progress[index], &entry, sizeof entry)) return STORE_IO;
    packets_saved = entry.packets_saved;
    return progress_status();
}

/* Byte-offset mode uses the same CRC frame layout as packet mode. */
StoreResult Store_Write(uint32_t image_crc, uint32_t offset,
                        const uint8_t *data, uint32_t length)
{
    if (offset % BLOCK_BYTES) return STORE_INVALID;
    return Store_SavePacket(image_crc, offset / BLOCK_BYTES, data, length);
}
