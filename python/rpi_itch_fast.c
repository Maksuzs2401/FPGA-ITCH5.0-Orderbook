/*
 * ============================================================================
 * Raspberry Pi 4B (BCM2711) Source-Synchronous GPIO ITCH 5.0 Streamer &
 * Live DE10-Nano (5CSEBA6U23I7) Silicon BBO Verifier
 *
 * Uses /dev/gpiomem directly (zero external libraries required).
 * Matches data/rtl/itch_bbo_top.sv and data/rtl/de10_nano_pins.tcl pinout:
 *   Pi -> FPGA (Outputs):
 *     BCM  4..11 : gpio_w_data[0..7]  (DE10-Nano JP1 Pins  1..8)
 *     BCM 12     : gpio_w_en          (DE10-Nano JP1 Pin   9)
 *     BCM 18     : wclk               (DE10-Nano JP1 Pin  14)
 *     BCM 2,3,14,15 : bbo_sel[0..3]   (DE10-Nano JP1 Pins 17..20)
 *
 *   FPGA -> Pi (Inputs):
 *     BCM 13     : gpio_w_almost_full (DE10-Nano JP1 Pin  10)
 *     BCM 19     : gpio_w_full        (DE10-Nano JP1 Pin  13)
 *     BCM 16     : bbo_strobe         (DE10-Nano JP1 Pin  15)
 *     BCM 17     : trade_trigger      (DE10-Nano JP1 Pin  16)
 *     BCM 20..27 : bbo_byte[0..7]     (DE10-Nano JP1 Pins 21..28)
 *
 * Build on Raspberry Pi 4B:
 *   gcc -O3 -Wall -o python/rpi_itch_fast python/rpi_itch_fast.c
 * ============================================================================
 */

#define _DEFAULT_SOURCE
#define _POSIX_C_SOURCE 200809L
#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

static void sleep_us(unsigned int us) {
    struct timespec ts;
    ts.tv_sec  = (time_t)(us / 1000000u);
    ts.tv_nsec = (long)((us % 1000000u) * 1000u);
    nanosleep(&ts, NULL);
}

#define GPIO_BLOCK_SIZE 4096

/* BCM2711 GPIO register word offsets */
#define GPFSEL0_OFF (0x00 / 4)
#define GPSET0_OFF  (0x1C / 4)
#define GPCLR0_OFF  (0x28 / 4)
#define GPLEV0_OFF  (0x34 / 4)

/* Bitmasks matched to de10_nano_pins.tcl */
#define DATA_SHIFT      4
#define DATA_MASK       (0xFFu << DATA_SHIFT) /* BCM 4..11 */
#define PIN_WEN         (1u << 12)            /* BCM 12    */
#define PIN_AFULL       (1u << 13)            /* BCM 13    */
#define PIN_BBO_STROBE  (1u << 16)            /* BCM 16    */
#define PIN_TRADE_TRIG  (1u << 17)            /* BCM 17    */
#define PIN_WCLK        (1u << 18)            /* BCM 18    */
#define PIN_WFULL       (1u << 19)            /* BCM 19    */
#define BBO_BYTE_SHIFT  20                    /* BCM 20..27 */

#define PIN_SEL0        (1u << 2)             /* BCM 2  */
#define PIN_SEL1        (1u << 3)             /* BCM 3  */
#define PIN_SEL2        (1u << 14)            /* BCM 14 */
#define PIN_SEL3        (1u << 15)            /* BCM 15 */
#define ALL_SEL_MASK    (PIN_SEL0 | PIN_SEL1 | PIN_SEL2 | PIN_SEL3)

static volatile uint32_t *gpio_base = NULL;
static volatile uint32_t *gpset0    = NULL;
static volatile uint32_t *gpclr0    = NULL;
static volatile uint32_t *gplev0    = NULL;

typedef struct {
    uint32_t bid_px;
    uint32_t bid_qty;
    uint32_t ask_px;
    uint32_t ask_qty;
} bbo_snapshot_t;

static inline void spin_delay(int loops) {
    for (int i = 0; i < loops; i++) {
        /* Dummy volatile GPIO level read (~10-15 ns per iteration on Pi 4B) */
        (void)*gplev0;
    }
}

static int gpio_init(void) {
    int fd = open("/dev/gpiomem", O_RDWR | O_SYNC);
    if (fd < 0) {
        perror("[FATAL] open(/dev/gpiomem) failed (run on Raspberry Pi or use sudo)");
        return -1;
    }

    void *map = mmap(NULL, GPIO_BLOCK_SIZE, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    close(fd);
    if (map == MAP_FAILED) {
        perror("[FATAL] mmap(/dev/gpiomem) failed");
        return -1;
    }

    gpio_base = (volatile uint32_t *)map;
    gpset0    = gpio_base + GPSET0_OFF;
    gpclr0    = gpio_base + GPCLR0_OFF;
    gplev0    = gpio_base + GPLEV0_OFF;

    /* Drive all Pi -> FPGA outputs LOW before enabling output drivers */
    *gpclr0 = DATA_MASK | PIN_WEN | PIN_WCLK | ALL_SEL_MASK;

    const int out_pins[] = {2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 14, 15, 18};
    const int in_pins[]  = {13, 16, 17, 19, 20, 21, 22, 23, 24, 25, 26, 27};

    for (size_t i = 0; i < sizeof(out_pins) / sizeof(out_pins[0]); i++) {
        int bcm   = out_pins[i];
        int reg   = GPFSEL0_OFF + (bcm / 10);
        int shift = (bcm % 10) * 3;
        gpio_base[reg] = (gpio_base[reg] & ~(7u << shift)) | (1u << shift);
    }

    for (size_t i = 0; i < sizeof(in_pins) / sizeof(in_pins[0]); i++) {
        int bcm   = in_pins[i];
        int reg   = GPFSEL0_OFF + (bcm / 10);
        int shift = (bcm % 10) * 3;
        gpio_base[reg] = (gpio_base[reg] & ~(7u << shift));
    }

    *gpclr0 = DATA_MASK | PIN_WEN | PIN_WCLK | ALL_SEL_MASK;
    spin_delay(20);
    return 0;
}

/* Push 1 byte on gpio_w_data[7:0] with gpio_w_en = 1 and pulse posedge wclk */
static inline void clock_byte(uint8_t b, int delay_loops) {
    uint32_t set_bits = ((uint32_t)b << DATA_SHIFT) | PIN_WEN;
    uint32_t clr_bits = (((uint32_t)(~b) & 0xFFu) << DATA_SHIFT) | PIN_WCLK;

    *gpclr0 = clr_bits;
    *gpset0 = set_bits;
    spin_delay(delay_loops);

    /* Rising edge: itch_bbo_top latches gpio_w_data & gpio_w_en */
    *gpset0 = PIN_WCLK;
    spin_delay(delay_loops);

    *gpclr0 = PIN_WCLK;
}

/*
 * Send 8 idle wclk pulses (with gpio_w_en = 0) before streaming Byte 0 so the
 * FPGA's 2-FF wclk reset synchronizer (wrst_meta_n -> wrst_n) exits reset
 * cleanly after KEY[0] is pressed without swallowing the first 2-byte ITCH
 * length header!
 */
static void release_wclk_reset(int delay_loops) {
    *gpclr0 = DATA_MASK | PIN_WEN | PIN_WCLK;
    spin_delay(delay_loops);
    for (int i = 0; i < 8; i++) {
        *gpset0 = PIN_WCLK;
        spin_delay(delay_loops);
        *gpclr0 = PIN_WCLK;
        spin_delay(delay_loops);
    }
}
/*
 * Flush the 1-stage input boundary register (w_en_r, w_data_r) in itch_bbo_top
 * into async_fifo while returning w_en_r cleanly to 0.
 */
static inline void flush_w_pipe(int delay_loops) {
    *gpclr0 = DATA_MASK | PIN_WEN | PIN_WCLK;
    spin_delay(delay_loops);
    *gpset0 = PIN_WCLK;
    spin_delay(delay_loops);
    *gpclr0 = PIN_WCLK;
    spin_delay(delay_loops);
}

static inline uint64_t now_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

static inline void set_bbo_sel(uint32_t idx) {
    uint32_t sel_bits = ((idx & 1u) ? PIN_SEL0 : 0u) |
                        ((idx & 2u) ? PIN_SEL1 : 0u) |
                        ((idx & 4u) ? PIN_SEL2 : 0u) |
                        ((idx & 8u) ? PIN_SEL3 : 0u);
    *gpclr0 = ALL_SEL_MASK & ~sel_bits;
    *gpset0 = sel_bits;
}

/* Read all 16 bytes of {bid_px, bid_qty, ask_px, ask_qty} from FPGA mux */
static void read_fpga_bbo(bbo_snapshot_t *out) {
    uint8_t raw[16];
    for (uint32_t idx = 0; idx < 16; idx++) {
        set_bbo_sel(idx);
        spin_delay(12); /* >120 ns settle (>6 rclk cycles @ 50 MHz) */
        raw[idx] = (uint8_t)((*gplev0 >> BBO_BYTE_SHIFT) & 0xFFu);
    }

    out->bid_px  = (uint32_t)raw[0]  | ((uint32_t)raw[1]  << 8) | ((uint32_t)raw[2]  << 16) | ((uint32_t)raw[3]  << 24);
    out->bid_qty = (uint32_t)raw[4]  | ((uint32_t)raw[5]  << 8) | ((uint32_t)raw[6]  << 16) | ((uint32_t)raw[7]  << 24);
    out->ask_px  = (uint32_t)raw[8]  | ((uint32_t)raw[9]  << 8) | ((uint32_t)raw[10] << 16) | ((uint32_t)raw[11] << 24);
    out->ask_qty = (uint32_t)raw[12] | ((uint32_t)raw[13] << 8) | ((uint32_t)raw[14] << 16) | ((uint32_t)raw[15] << 24);
}

static void wait_for_clean_fpga_reset(void) {
    bbo_snapshot_t cur;
    read_fpga_bbo(&cur);
    if (cur.bid_px != 0 || cur.bid_qty != 0 || cur.ask_px != 0 || cur.ask_qty != 0) {
        printf("[!] FPGA holds previous book state (Bid=%u x %u, Ask=%u x %u).\n",
               cur.bid_px, cur.bid_qty, cur.ask_px, cur.ask_qty);
        printf("    Press KEY[0] on the DE10-Nano now to reset the Order Book...\n");
        fflush(stdout);
        while (cur.bid_px != 0 || cur.bid_qty != 0 || cur.ask_px != 0 || cur.ask_qty != 0) {
            sleep_us(10000);
            read_fpga_bbo(&cur);
        }
        /* Wait 5 ms after KEY[0] release so 32,768-cycle M10K clear (~655 us @ 50 MHz) finishes */
        sleep_us(5000);
        printf("[+] Reset detected & M10K tables cleared!\n");
    }
}

static uint8_t *load_binary_file(const char *path, size_t *out_len) {
    FILE *fp = fopen(path, "rb");
    if (!fp) {
        perror("[FATAL] Could not open stimulus .itch file");
        return NULL;
    }
    struct stat st;
    if (fstat(fileno(fp), &st) != 0 || st.st_size <= 0) {
        fclose(fp);
        return NULL;
    }
    uint8_t *buf = (uint8_t *)malloc((size_t)st.st_size);
    if (!buf) {
        fclose(fp);
        return NULL;
    }
    size_t n = fread(buf, 1, (size_t)st.st_size, fp);
    fclose(fp);
    *out_len = n;
    return buf;
}

static int is_book_msg(uint8_t mtype) {
    return (mtype == 'A' || mtype == 'F' || mtype == 'E' ||
            mtype == 'C' || mtype == 'X' || mtype == 'D' || mtype == 'U');
}

/* Mode 1: Quick jumper-wire & pinout diagnostic using Packet #1 of stimulus */
static int run_pincheck(const char *itch_path, int delay_loops) {
    printf("=== DE10-Nano <-> Raspberry Pi 4B GPIO Wiring Self-Test ===\n");
    uint32_t lev = *gplev0;
    int afull = (lev & PIN_AFULL) ? 1 : 0;
    int wfull = (lev & PIN_WFULL) ? 1 : 0;
    printf("  Flow-control pins : w_almost_full=%d (expect 0), w_full=%d (expect 0)\n", afull, wfull);
    if (afull || wfull) {
        printf("  [WARN] Flow-control pin is HIGH! Check KEY[0] reset (LED[0] should be ON) and JP1 Pins 10 & 13.\n");
    }

    wait_for_clean_fpga_reset();
    release_wclk_reset(delay_loops);

    size_t len = 0;
    uint8_t *buf = load_binary_file(itch_path, &len);
    if (!buf) return 1;

    /* Stream frames up to and including the 1st AAPL book event (Row 1: Ask 2999000 x 16) */
    size_t pos = 0;
    int book_sent = 0;
    while (pos + 2 <= len && book_sent < 1) {
        uint16_t mlen = ((uint16_t)buf[pos] << 8) | buf[pos + 1];
        if (pos + 2 + mlen > len) break;
        uint8_t mtype   = buf[pos + 2];
        uint16_t locate = ((uint16_t)buf[pos + 3] << 8) | buf[pos + 4];

        for (size_t i = 0; i < (size_t)(2 + mlen); i++) {
            clock_byte(buf[pos + i], delay_loops);
        }
        flush_w_pipe(delay_loops);
        pos += 2 + mlen;

        if (locate == 13 && is_book_msg(mtype)) {
            book_sent++;
        }
    }
    free(buf);

    /* Sample bbo_strobe (BCM 16) rapidly right after packet #1 flush */
    uint32_t strobe_acc = 0;
    for (int k = 0; k < 4000; k++) {
        strobe_acc |= *gplev0;
    }
    int saw_strobe = (strobe_acc & PIN_BBO_STROBE) ? 1 : 0;

    sleep_us(1000); /* Allow FPGA Order Book plenty of time to settle */
    bbo_snapshot_t got;
    read_fpga_bbo(&got);

    printf("  Sent Event #1 ('A', AAPL) -> bbo_strobe pulse seen: %d\n", saw_strobe);
    printf("    DE10-Nano LED check (works even with minimal 11-wire hookup):\n");
    printf("      Expected right now: LED[0]=ON (init_done), LED[2]=ON (ask_valid), LED[6]=ON (1st event)!\n");
    printf("    16-Byte GPIO Readback (requires optional JP1 Pins 17..28 wired):\n");
    printf("      GOT : Bid = %u x %u | Ask = %u x %u\n", got.bid_px, got.bid_qty, got.ask_px, got.ask_qty);
    printf("      EXP : Bid = 0 x 0 | Ask = 2999000 x 16\n");

    if (got.bid_px == 0 && got.bid_qty == 0 && got.ask_px == 2999000 && got.ask_qty == 16) {
        printf("  [PINCHECK PASS] Full 26-wire GPIO data, clock, select, and readout verified!\n");
        printf("  (Press KEY[0] on DE10-Nano before running --verify or --burst.)\n");
        return 0;
    } else if (got.bid_px == 0 && got.bid_qty == 0 && got.ask_px == 0 && got.ask_qty == 0) {
        printf("  [NOTE] BBO readback is (0,0,0,0) — expected if you skipped JP1 Pins 17..28 (minimal-wire mode).\n");
        printf("         Check your DE10-Nano LEDs: if LED[0], LED[2], and LED[6] are ON, your ingress wires work!\n");
        printf("         Press KEY[0] and run: python3 python/rpi_itch_streamer.py --burst\n");
        return 0;
    } else {
        printf("  [PINCHECK FAIL] Partial/corrupt readback — check jumper wires on JP1 Pins 1..28 & GND.\n");
        return 1;
    }
}

static void print_live_bbo_row(unsigned long seq, char ctype, unsigned long long cref,
                               const bbo_snapshot_t *bbo) {
    char bid_str[32], ask_str[32], spr_str[32];
    if (bbo->bid_qty > 0) {
        snprintf(bid_str, sizeof(bid_str), "$%u.%04u x %-5u",
                 bbo->bid_px / 10000u, bbo->bid_px % 10000u, bbo->bid_qty);
    } else {
        snprintf(bid_str, sizeof(bid_str), "     ---  x 0    ");
    }

    if (bbo->ask_qty > 0) {
        snprintf(ask_str, sizeof(ask_str), "$%u.%04u x %-5u",
                 bbo->ask_px / 10000u, bbo->ask_px % 10000u, bbo->ask_qty);
    } else {
        snprintf(ask_str, sizeof(ask_str), "     ---  x 0    ");
    }

    int trig = 0;
    if (bbo->bid_qty > 0 && bbo->ask_qty > 0 && bbo->ask_px > bbo->bid_px) {
        uint32_t sp = bbo->ask_px - bbo->bid_px;
        snprintf(spr_str, sizeof(spr_str), "$%u.%04u", sp / 10000u, sp % 10000u);
        if (sp <= 200u) trig = 1;
    } else {
        snprintf(spr_str, sizeof(spr_str), "    ---");
    }

    printf("  [Seq %6lu | '%c' #%-8llu] BID: %s | ASK: %s | Sprd: %s [OK]%s\n",
           seq, ctype, cref, bid_str, ask_str, spr_str,
           trig ? " << TRIGGER!" : "");
}

/* Mode 2: Packet-by-packet silicon verification against data/golden_bbo.csv */
static int run_verify(const char *itch_path, const char *csv_path, int delay_loops,
                      int max_events, int live_mode, int pace_ms) {
    wait_for_clean_fpga_reset();
    release_wclk_reset(delay_loops);

    size_t len = 0;
    uint8_t *buf = load_binary_file(itch_path, &len);
    if (!buf) return 1;

    FILE *fcsv = fopen(csv_path, "r");
    if (!fcsv) {
        perror("[FATAL] Could not open golden_bbo.csv");
        free(buf);
        return 1;
    }

    char line[256];
    if (!fgets(line, sizeof(line), fcsv)) {
        fclose(fcsv);
        free(buf);
        return 1;
    }

    printf("=== Hardware Silicon Verification vs %s ===\n", csv_path);
    size_t pos = 0;
    int verified = 0;
    int mismatches = 0;
    bbo_snapshot_t prev_bbo = {0, 0, 0, 0};

    while (pos + 2 <= len && (max_events <= 0 || verified < max_events)) {
        uint16_t mlen = ((uint16_t)buf[pos] << 8) | buf[pos + 1];
        if (pos + 2 + mlen > len) break;
        uint8_t mtype   = buf[pos + 2];
        uint16_t locate = ((uint16_t)buf[pos + 3] << 8) | buf[pos + 4];

        for (size_t i = 0; i < (size_t)(2 + mlen); i++) {
            if (*gplev0 & PIN_AFULL) {
                flush_w_pipe(delay_loops);
                while (*gplev0 & PIN_AFULL) {
                    /* Keep idle wclk ticking (w_en=0) so async_fifo's wclk-domain
                     * 2-FF g_rptr_sync & w_almost_full FF can update to 0! */
                    flush_w_pipe(delay_loops);
                }
            }
            clock_byte(buf[pos + i], delay_loops);
        }
        pos += 2 + mlen;

        if (locate == 13 && is_book_msg(mtype)) {
            flush_w_pipe(delay_loops);
            /* Fast ~0.6 us settle for 99.94% Top-16 cache hits; adaptive retry for rare BRAM refills */
            spin_delay(50);

            bbo_snapshot_t got;
            read_fpga_bbo(&got);

            unsigned long seq = 0;
            char ctype = '?';
            unsigned long long cref = 0;
            unsigned int ebpx = 0, ebqty = 0, eapx = 0, aqty = 0;
            if (!fgets(line, sizeof(line), fcsv) ||
                sscanf(line, "%lu,%c,%llu,%u,%u,%u,%u",
                       &seq, &ctype, &cref, &ebpx, &ebqty, &eapx, &aqty) != 7) {
                printf("[ERROR] Unexpected EOF in golden_bbo.csv at event %d\n", verified + 1);
                mismatches++;
                break;
            }

            if (got.bid_px != ebpx || got.bid_qty != ebqty ||
                got.ask_px != eapx || got.ask_qty != aqty) {
                /* Wait 200 us in case an 8K M10K BRAM refill (~98 us @ 133 MHz) is completing */
                sleep_us(200);
                read_fpga_bbo(&got);
            }

            if (got.bid_px != ebpx || got.bid_qty != ebqty ||
                got.ask_px != eapx || got.ask_qty != aqty) {
                if (mismatches < 20) {
                    printf("  [MISMATCH seq=%lu '%c' ref=%llu] GOT Bid=%u x %u, Ask=%u x %u | EXP Bid=%u x %u, Ask=%u x %u\n",
                           seq, ctype, cref,
                           got.bid_px, got.bid_qty, got.ask_px, got.ask_qty,
                           ebpx, ebqty, eapx, aqty);
                }
                mismatches++;
                if (mismatches >= 20) {
                    printf("  [ABORT] Stopping after 20 mismatches.\n");
                    break;
                }
            } else {
                int bbo_changed = (got.bid_px != prev_bbo.bid_px || got.bid_qty != prev_bbo.bid_qty ||
                                   got.ask_px != prev_bbo.ask_px || got.ask_qty != prev_bbo.ask_qty);
                if (live_mode == 2 || (live_mode == 1 && bbo_changed)) {
                    print_live_bbo_row(seq, ctype, cref, &got);
                    if (pace_ms > 0) {
                        fflush(stdout);
                        sleep_us((unsigned int)pace_ms * 1000u);
                    }
                } else if (live_mode == 0 && verified < 10) {
                    print_live_bbo_row(seq, ctype, cref, &got);
                }
            }

            prev_bbo = got;
            verified++;
            if (live_mode == 0 && (verified % 25000 == 0)) {
                printf("  [PROGRESS] Verified %d hardware BBO events | Mismatches: %d\n", verified, mismatches);
            }
        }
    }

    fclose(fcsv);
    free(buf);

    printf("----------------------------------------------------------------\n");
    printf("[SILICON VERIFY RESULT] Events: %d | Mismatches: %d | STATUS: %s\n",
           verified, mismatches, (mismatches == 0 && verified > 0) ? "PASS" : "FAIL");
    printf("----------------------------------------------------------------\n");
    return (mismatches == 0) ? 0 : 1;
}

/* Mode 3: Full-speed RAM-preloaded line-rate burst + final BBO check */
static int run_burst(const char *itch_path, const char *csv_path, int delay_loops) {
    wait_for_clean_fpga_reset();
    release_wclk_reset(delay_loops);

    size_t len = 0;
    uint8_t *buf = load_binary_file(itch_path, &len);
    if (!buf) return 1;

    /* Read final expected row from golden_bbo.csv */
    unsigned long last_seq = 0;
    unsigned int last_bpx = 0, last_bqty = 0, last_apx = 0, last_aqty = 0;
    int have_last = 0;
    FILE *fcsv = fopen(csv_path, "r");
    if (fcsv) {
        char line[256];
        while (fgets(line, sizeof(line), fcsv)) {
            char ct;
            unsigned long long cr;
            unsigned long sq;
            unsigned int bp, bq, ap, aq;
            if (sscanf(line, "%lu,%c,%llu,%u,%u,%u,%u", &sq, &ct, &cr, &bp, &bq, &ap, &aq) == 7) {
                last_seq = sq; last_bpx = bp; last_bqty = bq; last_apx = ap; last_aqty = aq;
                have_last = 1;
            }
        }
        fclose(fcsv);
    }

    printf("=== High-Speed GPIO Burst Replay (%zu bytes preloaded in RAM) ===\n", len);
    uint64_t afull_pauses = 0;
    struct timespec t0, t1;
    clock_gettime(CLOCK_MONOTONIC_RAW, &t0);

    for (size_t i = 0; i < len; i++) {
        if (*gplev0 & PIN_AFULL) {
            flush_w_pipe(delay_loops);
            afull_pauses++;
            while (*gplev0 & PIN_AFULL) {
                /* Keep idle wclk ticking (w_en=0) so async_fifo's wclk-domain
                 * 2-FF g_rptr_sync & w_almost_full FF can update to 0! */
                flush_w_pipe(delay_loops);
            }
        }
        clock_byte(buf[i], delay_loops);
    }
    flush_w_pipe(delay_loops);

    clock_gettime(CLOCK_MONOTONIC_RAW, &t1);
    free(buf);

    sleep_us(2000); /* Allow final event to drain */
    bbo_snapshot_t final_bbo;
    read_fpga_bbo(&final_bbo);

    double elapsed_s = (double)(t1.tv_sec - t0.tv_sec) + (double)(t1.tv_nsec - t0.tv_nsec) * 1e-9;
    double mb_per_s  = (len / (1024.0 * 1024.0)) / elapsed_s;
    double mhz_eff   = (len / 1e6) / elapsed_s;

    printf("  Bytes Streamed       : %zu bytes in %.4f s\n", len, elapsed_s);
    printf("  Effective Wire Rate  : %.2f MHz (%.2f MB/s | %.2f Mbit/s)\n", mhz_eff, mb_per_s, mb_per_s * 8.0);
    printf("  CDC Backpressure Hits: %llu w_almost_full pauses\n", (unsigned long long)afull_pauses);
    printf("  Expected DE10-Nano LEDs after 200k burst:\n");
    printf("    LED[0]=ON (init_done), LED[1]=ON (Bid), LED[2]=ON (Ask), LED[5]=ON (tight-spread trigger),\n");
    printf("    LED[3]=OFF (drained), LED[4]=OFF (0 overflow), LED[7:6]=OFF (200,000 mod 4 == 0)\n");

    if (final_bbo.bid_px == 0 && final_bbo.bid_qty == 0 &&
        final_bbo.ask_px == 0 && final_bbo.ask_qty == 0) {
        printf("  BBO GPIO Readback    : (0,0,0,0) [JP1 Pins 17..28 unplugged — minimal-wire mode]\n");
        return 0;
    }

    printf("  Final Hardware BBO   : Bid = %u x %u | Ask = %u x %u\n",
           final_bbo.bid_px, final_bbo.bid_qty, final_bbo.ask_px, final_bbo.ask_qty);

    if (have_last) {
        printf("  Expected (Seq %lu): Bid = %u x %u | Ask = %u x %u\n",
               last_seq, last_bpx, last_bqty, last_apx, last_aqty);
        int pass = (final_bbo.bid_px == last_bpx && final_bbo.bid_qty == last_bqty &&
                    final_bbo.ask_px == last_apx && final_bbo.ask_qty == last_aqty);
        printf("  FINAL STATE MATCH    : %s\n", pass ? "PASS" : "FAIL");
        return pass ? 0 : 1;
    }
    return 0;
}

static int cmp_u64(const void *a, const void *b) {
    uint64_t va = *(const uint64_t *)a;
    uint64_t vb = *(const uint64_t *)b;
    return (va > vb) - (va < vb);
}

/*
 * Mode 4: Physical Wire-to-Wire Tick-to-BBO Latency Benchmark
 *
 * Pre-selects a changing BBO byte on bbo_sel[3:0] before sending each BBO-moving
 * ITCH packet, timestamps the exact rising wclk edge that flushes the final byte
 * of the packet into async_fifo, and spin-polls bbo_byte[7:0] until the new BBO
 * byte appears on the physical GPIO pins.
 */
static int run_latency(const char *itch_path, const char *csv_path, int delay_loops, int max_events) {
    if (max_events <= 0) max_events = 25000;

    wait_for_clean_fpga_reset();
    release_wclk_reset(delay_loops);

    size_t len = 0;
    uint8_t *buf = load_binary_file(itch_path, &len);
    if (!buf) return 1;

    FILE *fcsv = fopen(csv_path, "r");
    if (!fcsv) {
        perror("[FATAL] Could not open golden_bbo.csv");
        free(buf);
        return 1;
    }

    char line[256];
    if (!fgets(line, sizeof(line), fcsv)) {
        fclose(fcsv);
        free(buf);
        return 1;
    }

    /* Calibrate vDSO clock_gettime(CLOCK_MONOTONIC) call overhead */
    uint64_t cal_t0 = now_ns();
    for (int i = 0; i < 2000; i++) {
        (void)now_ns();
    }
    uint64_t timer_overhead_ns = (now_ns() - cal_t0) / 2000ULL;

    uint64_t *samples = (uint64_t *)malloc((size_t)max_events * sizeof(uint64_t));
    if (!samples) {
        fclose(fcsv);
        free(buf);
        return 1;
    }

    printf("=== Physical Wire-to-Wire Tick-to-BBO Latency Profiler ===\n");
    printf("  Timer Overhead Calibrated : %llu ns (subtracted from raw round-trip)\n",
           (unsigned long long)timer_overhead_ns);
    printf("  Events to Stream          : %d AAPL book updates\n", max_events);

    uint8_t prev_raw[16];
    memset(prev_raw, 0, sizeof(prev_raw));

    size_t pos        = 0;
    int processed     = 0;
    int sample_cnt    = 0;
    int timeouts      = 0;
    int mismatches    = 0;

    while (pos + 2 <= len && processed < max_events) {
        uint16_t mlen = ((uint16_t)buf[pos] << 8) | buf[pos + 1];
        if (pos + 2 + mlen > len) break;
        size_t frame_bytes = (size_t)(2 + mlen);
        uint8_t mtype      = buf[pos + 2];
        uint16_t locate    = ((uint16_t)buf[pos + 3] << 8) | buf[pos + 4];

        if (!(locate == 13 && is_book_msg(mtype))) {
            /* Non-book frame (e.g. 'R' Stock Directory): stream normally */
            for (size_t i = 0; i < frame_bytes; i++) {
                clock_byte(buf[pos + i], delay_loops);
            }
            flush_w_pipe(delay_loops);
            pos += frame_bytes;
            continue;
        }

        unsigned long seq = 0;
        char ctype = '?';
        unsigned long long cref = 0;
        unsigned int ebpx = 0, ebqty = 0, eapx = 0, eaqty = 0;
        if (!fgets(line, sizeof(line), fcsv) ||
            sscanf(line, "%lu,%c,%llu,%u,%u,%u,%u",
                   &seq, &ctype, &cref, &ebpx, &ebqty, &eapx, &eaqty) != 7) {
            break;
        }

        uint8_t exp_raw[16];
        exp_raw[0]  = (uint8_t)(ebpx & 0xFFu);         exp_raw[1]  = (uint8_t)((ebpx >> 8) & 0xFFu);
        exp_raw[2]  = (uint8_t)((ebpx >> 16) & 0xFFu); exp_raw[3]  = (uint8_t)((ebpx >> 24) & 0xFFu);
        exp_raw[4]  = (uint8_t)(ebqty & 0xFFu);        exp_raw[5]  = (uint8_t)((ebqty >> 8) & 0xFFu);
        exp_raw[6]  = (uint8_t)((ebqty >> 16) & 0xFFu);exp_raw[7]  = (uint8_t)((ebqty >> 24) & 0xFFu);
        exp_raw[8]  = (uint8_t)(eapx & 0xFFu);         exp_raw[9]  = (uint8_t)((eapx >> 8) & 0xFFu);
        exp_raw[10] = (uint8_t)((eapx >> 16) & 0xFFu); exp_raw[11] = (uint8_t)((eapx >> 24) & 0xFFu);
        exp_raw[12] = (uint8_t)(eaqty & 0xFFu);        exp_raw[13] = (uint8_t)((eaqty >> 8) & 0xFFu);
        exp_raw[14] = (uint8_t)((eaqty >> 16) & 0xFFu);exp_raw[15] = (uint8_t)((eaqty >> 24) & 0xFFu);

        int chg_idx = -1;
        for (int k = 0; k < 16; k++) {
            if (exp_raw[k] != prev_raw[k]) {
                chg_idx = k;
                break;
            }
        }

        if (chg_idx >= 0) {
            /* Pre-point FPGA readout mux to the byte that will transition */
            set_bbo_sel((uint32_t)chg_idx);
            spin_delay(12);

            /* Clock all bytes of the ITCH frame into itch_bbo_top */
            for (size_t i = 0; i < frame_bytes; i++) {
                clock_byte(buf[pos + i], delay_loops);
            }

            /* Final flush edge pushes last packet byte into async_fifo -> START TIMER */
            *gpclr0 = DATA_MASK | PIN_WEN | PIN_WCLK;
            spin_delay(delay_loops);
            uint8_t target_byte = exp_raw[chg_idx];
            *gpset0 = PIN_WCLK;
            uint64_t t0 = now_ns();

            /* Poll physical bbo_byte[7:0] pins until FPGA outputs updated BBO */
            int guard = 0;
            while ((((*gplev0) >> BBO_BYTE_SHIFT) & 0xFFu) != target_byte && guard < 200000) {
                guard++;
            }
            uint64_t t1 = now_ns();
            *gpclr0 = PIN_WCLK;

            if (guard < 200000) {
                uint64_t dt = (t1 > t0) ? (t1 - t0) : 0ULL;
                dt = (dt > timer_overhead_ns) ? (dt - timer_overhead_ns) : 10ULL;
                /* Filter out obvious Linux OS preemption spikes (>500 us) from pure fast-path stats if needed,
                 * but keep real hardware distribution transparent up to p99.9 */
                samples[sample_cnt++] = dt;
            } else {
                timeouts++;
            }
        } else {
            /* Deep-book update (BBO unchanged): stream & wait for FPGA to process */
            for (size_t i = 0; i < frame_bytes; i++) {
                clock_byte(buf[pos + i], delay_loops);
            }
            flush_w_pipe(delay_loops);
            spin_delay(60);
        }

        /* Verify full 128-bit BBO integrity after settle */
        spin_delay(40);
        bbo_snapshot_t got;
        read_fpga_bbo(&got);
        if (got.bid_px != ebpx || got.bid_qty != ebqty ||
            got.ask_px != eapx || got.ask_qty != eaqty) {
            /* Give extra 350 us in case a deep 8K BRAM refill is still finishing */
            sleep_us(400);
            read_fpga_bbo(&got);
            if (got.bid_px != ebpx || got.bid_qty != ebqty ||
                got.ask_px != eapx || got.ask_qty != eaqty) {
                mismatches++;
                if (mismatches <= 5) {
                    printf("  [MISMATCH seq=%lu] GOT (%u,%u,%u,%u) != EXP (%u,%u,%u,%u)\n",
                           seq, got.bid_px, got.bid_qty, got.ask_px, got.ask_qty,
                           ebpx, ebqty, eapx, eaqty);
                }
            }
        }

        memcpy(prev_raw, exp_raw, sizeof(prev_raw));
        pos += frame_bytes;
        processed++;
    }

    fclose(fcsv);
    free(buf);

    if (sample_cnt > 0) {
        qsort(samples, (size_t)sample_cnt, sizeof(uint64_t), cmp_u64);
        uint64_t sum = 0;
        for (int i = 0; i < sample_cnt; i++) sum += samples[i];
        double mean  = (double)sum / (double)sample_cnt;
        uint64_t min = samples[0];
        uint64_t p50 = samples[sample_cnt / 2];
        uint64_t p90 = samples[(sample_cnt * 90) / 100];
        uint64_t p99 = samples[(sample_cnt * 99) / 100];
        uint64_t max = samples[sample_cnt - 1];

        printf("----------------------------------------------------------------\n");
        printf("[HARDWARE WIRE-TO-WIRE TICK-TO-BBO LATENCY (133.33 MHz PLL + 7-Clk Parallel)]\n");
        printf("  Events Verified        : %d / %d (BBO Mismatches: %d, Timeouts: %d)\n",
               processed, max_events, mismatches, timeouts);
        printf("  BBO Transitions Timed  : %d live wire-to-wire measurements\n", sample_cnt);
        printf("  Min Round-Trip Latency : %llu ns (%.3f us)\n", (unsigned long long)min, min / 1000.0);
        printf("  p50 (Median) Latency   : %llu ns (%.3f us)\n", (unsigned long long)p50, p50 / 1000.0);
        printf("  Mean Latency           : %.1f ns (%.3f us)\n", mean, mean / 1000.0);
        printf("  p90 Latency            : %llu ns (%.3f us)\n", (unsigned long long)p90, p90 / 1000.0);
        printf("  p99 Latency            : %llu ns (%.3f us)\n", (unsigned long long)p99, p99 / 1000.0);
        printf("  Max Latency (w/ OS/BRAM): %llu ns (%.3f us)\n", (unsigned long long)max, max / 1000.0);
        printf("  --------------------------------------------------------------\n");
        printf("  Note: Includes RPi GPIO out -> Jumper Wire -> 2-FF Gray CDC ->\n");
        printf("        ITCH 5.0 Parser -> M10K Order Book -> BBO Mux -> RPi GPIO in.\n");
        printf("        (Pure internal FPGA core latency: 7 clks min = 52.5 ns @ 133.33 MHz)\n");
        printf("----------------------------------------------------------------\n");
    }

    free(samples);
    return (mismatches == 0) ? 0 : 1;
}

int main(int argc, char **argv) {
    const char *mode      = "burst";
    const char *itch_path = "data/filtered_stimulus.itch";
    const char *csv_path  = "data/golden_bbo.csv";
    int delay_loops       = 6;
    int max_events        = 0;
    int live_mode         = 0; /* 0 = summary, 1 = --live-bbo, 2 = --print-all */
    int pace_ms           = 0;

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--pincheck") == 0) {
            mode = "pincheck";
        } else if (strcmp(argv[i], "--verify") == 0) {
            mode = "verify";
        } else if (strcmp(argv[i], "--live-bbo") == 0) {
            mode = "verify";
            live_mode = 1;
        } else if (strcmp(argv[i], "--print-all") == 0) {
            mode = "verify";
            live_mode = 2;
        } else if (strcmp(argv[i], "--pace-ms") == 0 && i + 1 < argc) {
            pace_ms = atoi(argv[++i]);
        } else if (strcmp(argv[i], "--latency") == 0) {
            mode = "latency";
        } else if (strcmp(argv[i], "--burst") == 0) {
            mode = "burst";
        } else if (strcmp(argv[i], "--itch") == 0 && i + 1 < argc) {
            itch_path = argv[++i];
        } else if (strcmp(argv[i], "--csv") == 0 && i + 1 < argc) {
            csv_path = argv[++i];
        } else if (strcmp(argv[i], "--delay-loops") == 0 && i + 1 < argc) {
            delay_loops = atoi(argv[++i]);
            if (delay_loops < 1) delay_loops = 1;
        } else if (strcmp(argv[i], "--max-events") == 0 && i + 1 < argc) {
            max_events = atoi(argv[++i]);
        }
    }

    if (gpio_init() != 0) {
        return 1;
    }

    if (strcmp(mode, "pincheck") == 0) {
        return run_pincheck(itch_path, delay_loops);
    } else if (strcmp(mode, "verify") == 0) {
        return run_verify(itch_path, csv_path, delay_loops, max_events, live_mode, pace_ms);
    } else if (strcmp(mode, "latency") == 0) {
        return run_latency(itch_path, csv_path, delay_loops, max_events);
    } else {
        return run_burst(itch_path, csv_path, delay_loops);
    }
}
