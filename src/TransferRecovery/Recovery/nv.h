#ifndef RECOVERY_NV_H
#define RECOVERY_NV_H
#include <stdbool.h>
#include <stdint.h>
/* Addresses of the two 128 KiB sectors, supplied by the linker. */
extern const uint8_t __recovery_a[], __recovery_b[];
bool Nv_Erase(const void *bank);
bool Nv_Write(const void *destination, const void *source, uint32_t bytes);
#endif
