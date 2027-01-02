/* SPDX-License-Identifier: MIT */
/* Host test for src/trial_boot.c, src/flash_update.c and the waits in src/spi_flash.c, on a simulated SPI NOR. Built for
 * the MS2130S, and for the MS2130, which has the same trial boot as the MS2131, and where the host erases and writes the image itself */
#define TEST_SFRS
#include "test_common.h"

#include "../src/ms2130_regs.h"

#define FLASH_SIZE 0x80000u
#ifdef BOARD_MS2130S
#define IMAGE_LEN  0x18034u
#define SETTINGS   0x20             /* their sector */
#else
#define IMAGE_LEN  0xFC00u          /* the largest: code up to 0xFBCC */
#define SETTINGS   0x10
#endif
#define PAGES      ((IMAGE_LEN + 255u) / 256u)
static uint8_t flash[FLASH_SIZE];
static uint8_t cs = 1, dat, spif, sent, wren, cmd[5 + 256];
static unsigned pos, busy, erases[FLASH_SIZE / 4096], writes;
/* dead: SPIF never sets. ff: everything answers 0xFF. stuck: always busy. Each once writes >= fail_at */
static enum { OK, DEAD, FF, STUCK } fault;
static unsigned fail_at;
static unsigned long xfers;

static int failing(int kind) { return fault == (unsigned)kind && writes >= fail_at; }
static uint32_t cmd_addr(void) { return ((uint32_t)cmd[1] << 16 | cmd[2] << 8 | cmd[3]) % FLASH_SIZE; }
static uint8_t *cs_pin(void) { /* called for each assignment: ends a transaction in progress */
    if (!cs && pos && !failing(FF) && !failing(DEAD)) {
        if (cmd[0] == 0x06) wren = 1;
        if (cmd[0] == 0x20 && pos == 4) {
            CHECK(wren); wren = 0; writes++; busy = 50;
            memset(&flash[cmd_addr() & ~0xFFFu], 0xFF, 4096);
            erases[cmd_addr() >> 12]++;
        }
        if (cmd[0] == 0xD8 && pos == 4) {
            CHECK(wren); wren = 0; writes++; busy = 500;
            memset(&flash[cmd_addr() & ~0xFFFFu], 0xFF, 0x10000);
        }
        if (cmd[0] == 0x02) {
            CHECK(wren); CHECK((cmd_addr() & 0xFF) + pos - 4 <= 256); wren = 0; writes++; busy = 5;
            for (unsigned i = 4; i < pos; i++) flash[cmd_addr() + i - 4] &= cmd[i];
        }
    }
    pos = 0;
    return &cs;
}
static uint8_t queue[4];
static unsigned queued, answers;
static int fast;
/* Queue mode: four writes, then for a read command four reads. The hook sees no difference
 * between them, so it goes by the command. */
static uint8_t *data_reg(void) {
    if (SPICFG & 0xC0) {
        CHECK((SPICFG & 0xC0) == 0xC0 && (SPI_CTRL2 & 0xD0) == 0xD0 && pos >= 4);
        if (answers) return &queue[4 - answers--];
        CHECK(queued < 4);
        return &queue[queued++];
    }
    CHECK(!queued && !answers);
    sent = 1;
    return &dat;
}
static void shift(void);
static uint8_t *spif_bit(void) {
    if (queued) {
        CHECK(queued == 4);
        CHECK(SPICON == 0xC0);     /* the last completion was cleared */
        for (int i = 0; i < 4; i++) { dat = queue[i]; sent = 1; shift(); queue[i] = dat; }
        queued = 0;
        answers = cmd[0] == 0x03 ? 4 : 0;
        SPICON = 0x40;
    }
    shift();
    return &spif;
}
static void shift(void) {
    if (sent) {
        uint8_t in = dat;
        sent = 0; xfers++;
        CHECK(!cs);
        dat = 0xFF;
        if (pos < sizeof cmd) cmd[pos] = in;
        if (cmd[0] == 0x05 && pos == 1) dat = (failing(STUCK) || busy) ? 3 : 0;
        if (cmd[0] == 0x05 && pos == 1 && busy) busy--;
        if (cmd[0] == 0x9F && pos >= 1 && pos <= 3) dat = "\x5E\x60\x13"[pos - 1];
        if (cmd[0] == 0x03 && pos >= 4) dat = flash[(cmd_addr() + pos - 4) % FLASH_SIZE];
        if (cmd[0] == 0x03 || cmd[0] == 0x02 || cmd[0] == 0x20) CHECK(!busy || fault);
        if (failing(FF)) dat = 0xFF;
        pos++;
        spif = !failing(DEAD);
    }
}
#define SPI_CS (*cs_pin())
#define SPIDAT (*data_reg())
#define SPIF   (*spif_bit())

static unsigned drains;
void usb_hid_drain_long(void) { drains++; }
#ifdef BOARD_MS2130S
static int usb_works;
void restart_usb_works(void) { usb_works = 1; }
#endif
#include "../src/spi_flash.c"
#include "../src/flash_image.c"
#include "../src/trial_boot.c"
#ifdef BOARD_MS2130S
#include "../src/flash_update.c"
#else
#include "../src/flash_update.h"
#endif
#include "../src/settings.c"
static uint8_t hpd;
void hdmirx_set_hpd_policy(uint8_t p) { hpd = p; }
#ifndef BOARD_MS2130S
void video_set_latency(uint8_t v) { (void)v; }
void video_set_fit(uint8_t v) { (void)v; }
void video_set_first_copy(uint8_t v) { (void)v; }
void video_set_fast_usb(uint8_t v) { (void)v; }
#endif
static int pillarbox = -1;
void uvc_set_pillarbox(uint8_t enabled) { pillarbox = enabled; }

static uint8_t image[(IMAGE_LEN + 255) & ~255u];
static void reset(void) {
    memset(erases, 0, sizeof erases);
    writes = 0; fault = OK; fail_at = 0; busy = 0; wren = 0; xfers = 0;
    queued = answers = 0; SPICFG = 0; SPICON = 0xC0; SPI_CTRL2 = 0xD0; pos = 0; cs = 1;
}
#ifdef BOARD_MS2130S
static void put_page(unsigned page) {
    uint8_t buf[256];
    memcpy(buf, &image[page * 256], 256);
    flash_update_page(page * 256u, buf, 256, fast);
}
#else   /* flash_erase_image() in hid_cmd.c, then plain writes of pages, the first one last */
uint8_t flash_update_state;
void flash_update_abort(void) { flash_update_state = FLASH_UPDATE_IDLE; }
void flash_update_begin(void) {
    flash_trial_stop();
    spi_flash_block_erase(0);
}
static void put_page(unsigned page) {
    if (page) spi_flash_write_page(page * 256u, &image[page * 256], 256);
    if (page < PAGES - 1) return;
    spi_flash_write_page(0, image, 256);
    flash_update_state = FLASH_UPDATE_DONE;
}
#endif
static void update(unsigned from, unsigned to) { for (unsigned p = from; p < to; p++) put_page(p); }
#define SUM_LOW (IMAGE_LEN - 3)
/* What the ROM checks (the code never changes here) */
static int bootable(void) {
    return flash[0] == 0x3C && flash[1] == 0xC3
        && (flash[SUM_LOW - 1] << 8 | flash[SUM_LOW]) == flash_header_checksum(flash);
}
/* What the flash holds after n trials: the image, but with the lowest n bits that the checksum has cleared in both places */
static int marked(int n) {
    uint8_t bits = 0, v = image[SUM_LOW];
    while (n--) { bits |= (uint8_t)(v & -v); v &= (uint8_t)(v - 1); }
    return flash[0x2F] == (uint8_t)~bits && flash[SUM_LOW] == (image[SUM_LOW] & ~bits) && !memcmp(flash, image, 0x2F)
        && !memcmp(flash + 0x30, image + 0x30, SUM_LOW - 0x30) && !memcmp(flash + SUM_LOW + 1, image + SUM_LOW + 1, 2);
}

static void start(uint8_t why) {                         /* what the startup code clears, then main() */
    trial_dbg_cleared = 0; trial_dbg_state = TRIAL_OFF;
    flash_trial_clear_header(why);
}
static void new_image(void) { reset(); memcpy(flash, image, IMAGE_LEN); flash_update_abort(); }
static void boot(void) {
    new_image(); start(RESTART_COLD);
    CHECK(trial_dbg_cleared && trial_dbg_state == TRIAL_WAIT && !bootable() && writes == 1);
}

static void test_trial(void) {
    static const struct { int fault; unsigned at; } bad[] = { {DEAD, 0}, {DEAD, 1}, {FF, 0}, {FF, 1}, {STUCK, 0} };
    boot();
    CHECK(flash[0x2F] != 0xFF && !memcmp(flash, image, 0x2F) && !memcmp(flash + 0x30, image + 0x30, IMAGE_LEN - 0x30));
    for (unsigned i = 0; i < sizeof bad / sizeof *bad; i++) {
        new_image();
        fault = bad[i].fault; fail_at = bad[i].at;
        start(RESTART_COLD);                  /* must return */
        CHECK(trial_dbg_cleared == (bad[i].fault == STUCK));
        CHECK(xfers < 3000000);
    }
    /* No image, one that the ROM wouldn't start, a stock header with a long name, no bit to clear: nothing is written */
    for (int i = 0; i < 4; i++) for (int why = 0; why < 2; why++) {
        new_image();
        if (i == 0) memset(flash, 0xFF, 16);
        if (i == 1) flash[8] ^= 3;
        if (i == 2) { flash[0x2F] = 'o'; flash[SUM_LOW - 1] = (uint8_t)(flash_header_checksum(flash) >> 8);
                      flash[SUM_LOW] = (uint8_t)flash_header_checksum(flash); }
        if (i == 3) { flash[0x10] = (uint8_t)(flash[0x10] - image[SUM_LOW]); flash[SUM_LOW] = 0; CHECK(bootable()); }
        start(why ? RESTART_REQUEST : RESTART_COLD);
        CHECK(!trial_dbg_cleared && trial_dbg_state == TRIAL_OFF && !writes);
        flash_trial_usb_works(); CHECK(!writes);
    }
}

/* A restart without a power cycle: the program in RAM may not be the image in flash any more */
static void test_trial_restart(void) {
    new_image(); start(RESTART_REQUEST);
    CHECK(!writes && bootable() && trial_dbg_state == TRIAL_OFF);
    boot();                                   /* power-up, then a restart before the 3 s are over */
    start(RESTART_REQUEST);
    CHECK(trial_dbg_state == TRIAL_WAIT && writes == 1);   /* goes on waiting to put it right */
    flash_trial_usb_works(); CHECK(trial_dbg_state == TRIAL_DONE && bootable() && marked(1));
}

static void test_restore(void) {
    boot();
    flash_trial_usb_works();
    CHECK(trial_dbg_state == TRIAL_DONE && bootable() && marked(1) && writes == 2);
    for (unsigned s = 0; s < FLASH_SIZE / 4096; s++) CHECK(!erases[s]);
    flash_trial_usb_works(); CHECK(writes == 2);

    /* the header in the flash isn't the one from the start any more: nothing is written */
    static const unsigned at[] = { 0, 2, 0x08, 0x1F, 0x2F, IMAGE_LEN - 4, IMAGE_LEN - 3 };
    for (unsigned i = 0; i < sizeof at / sizeof *at; i++) {
        boot(); flash[at[i]] ^= 0x60; flash_trial_usb_works();
        CHECK(trial_dbg_state == TRIAL_FAILED && writes == 1 && !bootable());
    }
    /* an update at any point wins */
    for (unsigned n = 0; n <= PAGES; n++) {
        boot();
        if (!n) flash_trial_usb_works();
        flash_update_begin(); update(0, n); flash_trial_usb_works(); CHECK(n == PAGES || !bootable());
        update(n, PAGES); flash_trial_usb_works();
        CHECK(flash_update_state == FLASH_UPDATE_DONE && !memcmp(flash, image, IMAGE_LEN));
    }
    /* the flash fails before the write or during it: never DONE, and it returns */
    for (unsigned k = DEAD; k <= STUCK; k++) for (unsigned w = 1; w < 3; w++) {
        boot(); fault = k; fail_at = w; xfers = 0; flash_trial_usb_works();
        CHECK(trial_dbg_state == TRIAL_FAILED && !flash_trial_pending() && xfers < 3000000 && bootable() == (w == 2 || k == STUCK));
    }
}

/* One trial per image, not one per boot */
static void test_mark(void) {
    boot(); flash_trial_usb_works(); CHECK(marked(1) && bootable());
    reset();
    for (int i = 0; i < 50; i++) {
        start(RESTART_COLD); CHECK(trial_dbg_state == TRIAL_OFF && !trial_dbg_cleared);
        if (i & 1) flash_trial_usb_works();
    }
    CHECK(!writes && bootable());
    /* Restarts leave it alone */
    start(RESTART_REQUEST); CHECK(!writes && trial_dbg_state == TRIAL_OFF);
#ifdef BOARD_MS2130S
    /* Its watchdog's, too, when USB is known to work. A hang before that takes it out of the ROM's hands... */
    start(RESTART_WATCHDOG); CHECK(!writes && trial_dbg_state == TRIAL_OFF);
    for (int n = 2; n < 9; n++) {
        const int left = __builtin_popcount(image[SUM_LOW]) >= n;       /* each time takes a bit */
        reset();
        start(RESTART_HUNG); CHECK(writes == (unsigned)left && bootable() == !left);
        CHECK(trial_dbg_state == (left ? TRIAL_WAIT : TRIAL_OFF));
        start(RESTART_HUNG); CHECK(writes == (unsigned)left);
        /* ...until a host has used the card after all, also across one more restart */
        start(RESTART_REQUEST);
        flash_trial_usb_works();
        CHECK(bootable() && (!left || (trial_dbg_state == TRIAL_DONE && marked(n))));
    }
    /* A backup with those bits that another tool writes is an image like any other */
    uint8_t was[sizeof image];
    memcpy(was, image, sizeof was); memcpy(image, flash, IMAGE_LEN);
    usb_works = 0; flash_update_begin(); CHECK(usb_works);
    update(0, 0x181); CHECK(bootable() && flash_update_state == FLASH_UPDATE_DONE && !memcmp(flash, image, IMAGE_LEN));
    memcpy(image, was, sizeof was);
#endif
}

#ifdef BOARD_MS2130S
static void test_update(void) {
    memset(flash, 0x55, sizeof flash);
    reset(); flash_update_begin(); update(0, 0x180);
    CHECK(!bootable() && flash[0] == 0xFF);
    CHECK(flash_update_state == FLASH_UPDATE_ACTIVE && flash_update_next == 0x180);
    put_page(0x180);
    CHECK(flash_update_state == FLASH_UPDATE_DONE && flash_update_next == 0xFFFF);
    CHECK(!memcmp(flash, image, IMAGE_LEN));
    for (unsigned p = 0; p < 0x181; p++) {
        uint8_t b[256];
        spi_flash_read_page_fast(p * 256u, b);
        CHECK(!spi_flash_error && !memcmp(b, flash + p * 256, 256) && cs == 1 && !(SPICFG & 0xC0));
    }
    for (unsigned s = 0; s < FLASH_SIZE / 4096; s++) CHECK(erases[s] == (s < 0x19));
    CHECK(flash[0x19000] == 0x55);
    put_page(0);                             /* finished: the image area is closed again */
    CHECK(writes == 0x19 + 0x181 + 1);
}

static void test_refused(void) {
    uint8_t buf[256];
    reset(); flash_update_begin(); put_page(0); put_page(0x180); CHECK(!bootable());
    update(1, 0x181); CHECK(!bootable());    /* no way back in without a new erase */
    flash_update_begin(); update(0, 7); update(8, 0x181); CHECK(!bootable());
    flash_update_begin(); update(0, 8); update(7, 0x181); CHECK(!bootable());
    flash_update_begin(); update(1, 0x181); CHECK(!bootable());
    flash_update_begin(); update(0, 0x180);
    memcpy(buf, image + 0x18000, 256); flash_update_page(0x18000, buf, 4, fast); CHECK(!bootable());
    put_page(0x180); CHECK(!bootable());
    flash_update_begin(); update(0, 0x100); flash_update_abort(); update(0x100, 0x181); CHECK(!bootable());
    for (unsigned i = 0; i < 4; i++) {       /* magic, header, code, trailer */
        static const unsigned at[] = { 1, 8, 0x12345, 0x18033 };
        image[at[i]] ^= 1;
        flash_update_begin(); update(0, 0x181);
        CHECK(flash[0] == 0xFF && flash[1] == 0xFF);
        image[at[i]] ^= 1;
    }
    flash_update_begin(); update(0, 0x181); CHECK(bootable());
}

static void test_faults(void) {
    static const unsigned at[] = { 0, 1, 2, 18, 0x100, 0x19 + 0x180 };
    for (unsigned k = DEAD; k <= STUCK; k++) for (unsigned i = 0; i < sizeof at / sizeof *at; i++) {
        memset(flash, 0x55, sizeof flash);
        reset(); fault = k; fail_at = at[i];
        flash_update_begin(); update(0, 0x181);
        CHECK(!bootable() && flash_update_state == FLASH_UPDATE_FAILED);
        reset(); flash_update_begin(); update(0, 0x181);   /* the flash answers again: retry works */
        CHECK(!memcmp(flash, image, IMAGE_LEN));
    }
}
#endif

/* A replug: the start-up code clears the RAM, then settings_init() reads the flash */
static void replug(void) {
    settings_dbg_state = SETTINGS_ST_DISABLED;
    settings_dbg_next_slot = 0;
    settings_dbg_erases = settings_dbg_write_errs = unsaved = 0;
    settings_init();
}

/* Saved settings: kept over a restart, never outside their sector */
static void test_settings(void) {
    boot(); memset(flash + IMAGE_LEN, 0xFF, FLASH_SIZE - IMAGE_LEN);
    replug(); settings_apply();
    CHECK(settings_state() == SETTINGS_ST_EMPTY && hpd == HDMI_HPD_ALWAYS);
    CHECK(settings_set(SETTING_HPD_ON_STREAM, 1) == SETTINGS_OK && settings_set(SETTING_FORCE_USB2, 0) == SETTINGS_OK);
    replug(); settings_apply();
    CHECK(settings_state() == SETTINGS_ST_LOADED && settings_slots_used() == 2 && hpd == HDMI_HPD_ON_STREAM);
    CHECK(settings_get(SETTING_HPD_ON_STREAM) == 1 && settings_get(SETTING_FORCE_USB2) == 0);
    for (int i = 0; i < 600; i++) CHECK(settings_set(SETTING_FORCE_USB2, (uint8_t)(i & 1)) == SETTINGS_OK);   /* wraps */
    CHECK(erases[SETTINGS] >= 2); replug();
    CHECK(settings_get(SETTING_FORCE_USB2) == 1 && settings_get(SETTING_HPD_ON_STREAM) == 1);
    /* An update leaves them alone, and a dead flash is reported */
    flash_update_begin(); update(0, PAGES); CHECK(flash_update_state == FLASH_UPDATE_DONE);
    replug(); CHECK(settings_get(SETTING_HPD_ON_STREAM) == 1);
    CHECK(settings_reset() == SETTINGS_OK); replug(); CHECK(settings_get(SETTING_HPD_ON_STREAM) == SETTINGS_UNSET);
    for (unsigned a = PAGES * 256; a < FLASH_SIZE; a++) CHECK(a >> 12 == SETTINGS || flash[a] == 0xFF);
    fault = DEAD; fail_at = 0;
    CHECK(settings_set(SETTING_FORCE_USB2, 1) == SETTINGS_ERR_WRITE); CHECK(xfers < 30000000);
    replug(); CHECK(settings_state() == SETTINGS_ST_DISABLED && settings_set(SETTING_FORCE_USB2, 1) == SETTINGS_ERR_DISABLED);
}

int main(void) {
    /* The wait for an erase has to let USB events through all the time */
    drains = 0;
    spi_flash_sector_erase(0x21000uL);
    CHECK(!busy && !spi_flash_error && drains >= 50);
    memset(erases, 0, sizeof erases);
    writes = 0;

    unsigned h = 0, c = 0;
    memset(image, 0xFF, sizeof image);
    for (unsigned i = 0; i < IMAGE_LEN - 4; i++) image[i] = (uint8_t)(i * 7 + (i >> 8));
    memset(image, 0xFF, 0x30);                             /* as tools/pack_fw.py makes it */
    image[0] = 0x3C; image[1] = 0xC3;
    image[2] = 0x80; image[3] = 0; image[8] = 0x80; image[9] = image[10] = image[11] = 0;
#ifndef BOARD_MS2130S
    image[2] = (IMAGE_LEN - 0x34) >> 8; image[3] = (IMAGE_LEN - 0x34) & 0xFF;
#endif
    for (unsigned i = 2; i < 0x30; i++) if (i < 0xC || i > 0xF) h += image[i];
    for (unsigned i = 0x30; i < IMAGE_LEN - 4; i++) c += image[i];
    image[IMAGE_LEN - 4] = h >> 8; image[IMAGE_LEN - 3] = h; image[IMAGE_LEN - 2] = c >> 8; image[IMAGE_LEN - 1] = c;
    test_trial(); test_trial_restart();
    test_restore();
    for (fast = 0; fast < 2; fast++) {
#ifdef BOARD_MS2130S
        test_update();
        test_refused();
        test_faults();
#endif
        test_mark();
        test_settings();
    }
    puts("flash_update_test passed");
    return 0;
}
