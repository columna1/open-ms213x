/* SPDX-License-Identifier: MIT */
/* Trial boot of a new image. A release is built without this file (Makefile) */
#include "trial_boot.h"
#include "flash_image.h"
#include "spi_flash.h"
#include "restart.h"

#ifdef BOARD_MS2130S
#define SUMS_AT (0x018000uL + FLASH_HEADER_LEN)
#else                           /* behind the code, whose length is in the header */
#define SUMS_AT (uint16_t)(((uint16_t)trial_hdr[2] << 8 | trial_hdr[3]) + FLASH_HEADER_LEN)
#endif

__xdata uint8_t trial_dbg_state;    /* TRIAL_* */
__xdata uint8_t trial_dbg_cleared;  /* 1 = this boot found or made its image not bootable */
static __xdata uint8_t trial_hdr[FLASH_HEADER_LEN], trial_sum[2];
static __xdata uint16_t trial_diff; /* what the stored header checksum is too high by: 0 = the ROM starts the image */

/* Read the header and its checksum. Returns 0 without an answer that makes sense */
static uint8_t trial_load(void) {
    spi_flash_read(0uL, trial_hdr, FLASH_HEADER_LEN);
    if (spi_flash_error || !flash_magic_ok(trial_hdr)) return 0u;
    spi_flash_read(SUMS_AT, trial_sum, 2u);
    if (spi_flash_error) return 0u;
    trial_diff = (uint16_t)((uint16_t)trial_sum[0] << 8 | trial_sum[1]) - flash_header_checksum(trial_hdr);
    return 1u;
}

/* Is the checksum wrong by one bit that can be cleared in it? */
static uint8_t trial_cleared(void) {
    uint8_t d = (uint8_t)trial_diff;
    return !(trial_diff >> 8) && (trial_sum[1] & d) && !(d & (uint8_t)(d - 1u));
}

/*
 * Trial boot of a new image: it runs from RAM, so make its own header checksum wrong in flash before touching
 * USB. If USB never comes up, a replug finds no valid image and the ROM's USB loader (534d:2130, on the
 * MS2130S 345f:0001) takes over, without opening the case. Only write after reading a good header, and give up after
 * two failed writes: USB must come up even when the flash does not answer.
 *
 * Flash bits go from 1 to 0 without an erase. So this clears one in the header's last byte, which is also set in the
 * checksum, and flash_trial_usb_works() clears it there as well: then the two match again. The byte isn't FF any more,
 * which says that this image has had USB working: a boot must not wear the flash.
 *
 * If such an image hangs before USB has worked in this run, the MS2130S's watchdog restarts it (RESTART_HUNG), and then
 * the next bit is cleared. After any other restart (restart.c) a valid header stays: the program in RAM may no longer
 * be the image in flash. A header that this program had cleared before the restart is put right as usual.
 */
void flash_trial_clear_header(uint8_t why) {
    uint8_t failed = 0u, bit;
    for (uint8_t n = 0; n < 8u; n++) {
        if (!trial_load()) {
            spi_flash_read_uid(trial_hdr); /* also takes the flash out of continuous-read mode */
            continue;
        }
        if (trial_cleared()) {
            trial_dbg_cleared = 1u;
            trial_dbg_state = TRIAL_WAIT;
            return;
        }
        if (trial_diff || failed == 2u) return;
        bit = trial_hdr[FLASH_TRIAL_AT];
#ifdef BOARD_MS2130S
        if (why != RESTART_HUNG)
#endif
        if (why != RESTART_COLD || bit != 0xFFu) return;
        bit &= trial_sum[1];
        if (!bit) return;               /* none left */
        bit &= (uint8_t)(0u - bit);     /* the lowest one */
        trial_hdr[0] = (uint8_t)(trial_hdr[FLASH_TRIAL_AT] - bit);
        spi_flash_write_page(FLASH_TRIAL_AT, trial_hdr, 1u);
        if (spi_flash_error) failed++;
    }
}

/* One byte to write, so a running stream doesn't notice. Cut off by a power cut, the card is in the ROM loader as before */
void flash_trial_usb_works(void) {
    if (trial_dbg_state != TRIAL_WAIT) return;
    trial_dbg_state = TRIAL_FAILED;
    if (!trial_load() || !trial_cleared()) return;
    trial_sum[1] -= (uint8_t)trial_diff;
    spi_flash_write_page(SUMS_AT + 1u, &trial_sum[1], 1u);
    if (!spi_flash_error && trial_load() && !trial_diff) trial_dbg_state = TRIAL_DONE;
}

void flash_trial_stop(void) {
    trial_dbg_state = TRIAL_OFF;
}
