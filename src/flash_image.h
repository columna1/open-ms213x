/* SPDX-License-Identifier: MIT */
#ifndef FLASH_IMAGE_H
#define FLASH_IMAGE_H

#include <stdint.h>

/*
 * The image in the flash: 48-byte header, code (96 KB on the MS2130S), header and code checksums (big endian).
 * The mask ROM only boots an image that starts with the magic.
 */
#define FLASH_HEADER_LEN 0x30u
#define FLASH_MAGIC0     0x3Cu
#define FLASH_MAGIC1     0xC3u
#define FLASH_DATE_AT    0x0Cu  /* 4 bytes that the header's checksum leaves out: the stock build date, FF in ours */
#define FLASH_TRIAL_AT   0x2Fu  /* FF in a new image of ours, not any more once it has been started (trial_boot.c) */

#define flash_magic_ok(p) ((p)[0] == FLASH_MAGIC0 && (p)[1] == FLASH_MAGIC1)

uint16_t flash_header_checksum(const __xdata uint8_t *p);     /* the magic and the date don't count */

#endif /* FLASH_IMAGE_H */
