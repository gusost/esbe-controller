/* ESBE Sniffer - receive-only logger for the radio link of an ESBE CRB122
 * heating controller (Radiocrafts RC1180 module, 868 MHz, FSK).
 *
 * Scan:   hops quickly over the module's channels and shows where bursts appear.
 * Listen: stays on one channel and saves every burst as raw pulse lengths.
 *         Unlike the stock "Read RAW" it keeps pulses of 50 us and shorter,
 *         which is needed because one bit at 19.0 kbit/s lasts 52.6 us.
 *
 * Packets: (hold OK in Scan) stays on one channel and saves the bits that the radio itself
 *         recovers. For messages too fast for Listen: above about 40 kbit/s one bit is
 *         shorter than the 16 us that the Flipper's pulse timer needs.
 *
 * Every register is written on its own: the bus runs at 8 MHz, and the radio allows bursts
 * without pauses only up to 6.5 MHz.
 *
 * The app never transmits: it contains no transmit call, and the power table
 * is loaded with zeros. Files are plain text, so the Sub-GHz app can't replay them.
 */
#include <furi.h>
#include <furi_hal.h>
#include <gui/gui.h>
#include <input/input.h>
#include <notification/notification_messages.h>
#include <storage/storage.h>
#include <lib/drivers/cc1101_regs.h>

#define TAG        "EsbeSniffer"
#define DATA_DIR   EXT_PATH("apps_data/esbe_sniffer")
#define CH_COUNT   16
#define CH_SHORT   7
#define ROWS       6
#define RING_SIZE  16384u /* power of two, 32 kB */
#define RING_MASK  (RING_SIZE - 1u)
#define TRACE_MAX  600
#define PRE_TICKS  12
#define HANG_MS    150
#define SCAN_GAP   40
#define DWELL_US   600
#define RSSI_FLOOR (-128)
#define VERSION    "1.8"
#define SETTLE_MS  20
#define CAL_US     1500
#define FILTER_102 0xC9 /* MDMCFG4: 102 kHz channel filter */
#define PACKET_HANG_MS 20
#define PACKET_MAX_MS  400
#define FIFO_SIZE      64

static const uint32_t channels[CH_COUNT] = {
    868050000, 868150000, 868250000, 868350000, 868450000, 868550000, 868650000, 868750000,
    868850000, 868950000, 869050000, 869150000, 869525000, 869750000, 869850000, 869950000};

/* GFSK, 19.0 kbit/s, 203 kHz filter, 19 kHz deviation, demodulated data on GDO0.
 * Register/value pairs, a zero pair, then the power table: all zeros on purpose. */
static const uint8_t preset[] = {
    0x02, 0x0D, 0x0B, 0x06, 0x08, 0x32, 0x07, 0x04, 0x14, 0x00, 0x13, 0x02, 0x12,
    0x14, 0x11, 0x7F, 0x10, 0x89, 0x15, 0x34, 0x18, 0x18, 0x19, 0x16, 0x1D, 0x91,
    0x1C, 0x00, 0x1B, 0x07, 0x20, 0xFB, 0x22, 0x10, 0x21, 0x56, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};

typedef enum {
    ModeScan,
    ModeListen,
    ModePackets,
} Mode;

enum {
    ErrReady = 1, /* the radio did not get ready within 2 ms */
    ErrSpi = 2, /* the bus call failed */
    ErrState = 4, /* the radio was not receiving when the level was read */
    ErrRegs = 8, /* frequency or calibration did not read back as written */
};
#define REGS_LINES 10 /* examples of wrong registers to log per visit */

typedef struct {
    FuriMutex* mutex;
    FuriMessageQueue* input;
    NotificationApp* notifications;
    Storage* storage;
    File* file;
    FuriString* line;
    uint32_t start_tick;

    /* Set by the main thread */
    volatile bool stop;
    volatile bool snapshot;
    volatile uint32_t config_id;
    Mode mode;
    uint8_t cursor;
    bool wide;
    int threshold;

    /* Results, set by the worker, protected by mutex */
    int level[CH_COUNT]; /* latest sweep */
    int peak[CH_COUNT]; /* strongest since the start, or since Left was pressed */
    uint32_t hits[CH_COUNT];
    int now_rssi;
    uint32_t events;
    uint32_t rejected; /* hits dropped because the radio was not set up right */
    uint32_t saved;
    int last_peak;
    uint32_t last_ms;
    uint32_t last_tick;
    bool file_error;
    uint32_t packet_rate; /* what the radio is set to right now */
    char message[32]; /* the thermostat's last message, for the screen */
    uint32_t messages; /* how many so far */

    /* Pulse ring, filled from the capture interrupt. Bit 15 = level, rest = us */
    uint16_t* ring;
    volatile uint32_t head;
    volatile bool frozen;
    int8_t trace[TRACE_MAX];
} App;

/* ---------- file ---------- */

static void file_write(App* app, const char* text, size_t size) {
    if(!storage_file_is_open(app->file)) return;
    if(storage_file_write(app->file, text, size) != size) app->file_error = true;
}

static void file_flush_line(App* app) {
    file_write(app, furi_string_get_cstr(app->line), furi_string_size(app->line));
    furi_string_reset(app->line);
}

static void file_open(App* app) {
    storage_simply_mkdir(app->storage, EXT_PATH("apps_data"));
    storage_simply_mkdir(app->storage, DATA_DIR);
    DateTime dt;
    furi_hal_rtc_get_datetime(&dt);
    char path[96];
    snprintf(
        path,
        sizeof(path),
        "%s/capture_%04u%02u%02u_%02u%02u%02u.txt",
        DATA_DIR,
        dt.year,
        dt.month,
        dt.day,
        dt.hour,
        dt.minute,
        dt.second);
    if(!storage_file_open(app->file, path, FSAM_WRITE, FSOM_CREATE_ALWAYS)) {
        app->file_error = true;
        FURI_LOG_E(TAG, "Cannot create %s", path);
        return;
    }
    furi_string_printf(
        app->line,
        "ESBE Sniffer " VERSION
        "\nStarted: %04u-%02u-%02u %02u:%02u:%02u\nPreset: GFSK 19.0 kbit/s, 203 kHz filter in Listen, 102 kHz in Scan\n",
        dt.year,
        dt.month,
        dt.day,
        dt.hour,
        dt.minute,
        dt.second);
    file_flush_line(app);
    FURI_LOG_I(TAG, "Logging to %s", path);
}

/* Send the prepared line to the log and the file */
static void log_line(App* app) {
    FURI_LOG_I(TAG, "%s", furi_string_get_cstr(app->line));
    furi_string_cat_printf(app->line, "\n");
    file_flush_line(app);
}

/* ---------- radio, scan mode ---------- */

static uint8_t radio_errors; /* Err bits, collected until the hop is over */

/* Taking the bus costs about 0.1 ms, so a whole sweep keeps it. The radio shares it with
 * the NFC chip only. It must be given back before any furi_hal_subghz function is used.
 * The radio accepts several commands in a row this way, the firmware does it too. */
static void radio_take(void) {
    furi_hal_spi_acquire(&furi_hal_spi_bus_handle_subghz);
}

static void radio_give(void) {
    furi_hal_spi_release(&furi_hal_spi_bus_handle_subghz);
}

static void radio_wait_ready(const FuriHalSpiBusHandle* bus) {
    FuriHalCortexTimer timer = furi_hal_cortex_timer_get(2000);
    while(furi_hal_gpio_read(bus->miso)) {
        if(furi_hal_cortex_timer_is_expired(timer)) {
            radio_errors |= ErrReady;
            return;
        }
    }
}

/* A single command. Longer data must not be sent this way: it goes out without pauses,
 * too fast for the radio at 8 MHz. */
static void radio_strobe(uint8_t strobe) {
    const FuriHalSpiBusHandle* bus = &furi_hal_spi_bus_handle_subghz;
    radio_wait_ready(bus);
    if(!furi_hal_spi_bus_tx(bus, &strobe, 1, CC1101_TIMEOUT)) radio_errors |= ErrSpi;
}

/* Returns the status byte that the radio sends back with every transfer */
static uint8_t radio_transfer(uint8_t header, uint8_t* data, size_t size) {
    const FuriHalSpiBusHandle* bus = &furi_hal_spi_bus_handle_subghz;
    uint8_t tx[4] = {header, 0, 0, 0};
    uint8_t rx[4] = {0};
    furi_check(size <= 3);
    radio_wait_ready(bus);
    if(!furi_hal_spi_bus_trx(bus, tx, rx, size + 1, CC1101_TIMEOUT)) radio_errors |= ErrSpi;
    memcpy(data, &rx[1], size);
    return rx[0];
}

static uint8_t radio_read(uint8_t address, uint8_t* data, size_t size) {
    return radio_transfer(address | CC1101_READ | CC1101_BURST, data, size);
}

/* Configuration registers one at a time, which is within the radio's limits at 8 MHz */
static void radio_read_singly(uint8_t address, uint8_t* data, size_t size) {
    for(size_t i = 0; i < size; i++)
        radio_transfer((address + i) | CC1101_READ, &data[i], 1);
}

/* One address and one value per transfer, with the same bus call as the firmware's own
 * driver. That call waits for each byte to come back before it sends the next one. */
static void radio_write_singly(uint8_t address, const uint8_t* data, size_t size) {
    const FuriHalSpiBusHandle* bus = &furi_hal_spi_bus_handle_subghz;
    for(size_t i = 0; i < size; i++) {
        const uint8_t tx[2] = {address + i, data[i]};
        uint8_t rx[2] = {0};
        radio_wait_ready(bus);
        if(!furi_hal_spi_bus_trx(bus, tx, rx, sizeof(tx), CC1101_TIMEOUT)) radio_errors |= ErrSpi;
    }
}

static int radio_rssi(void) {
    uint8_t raw = 0;
    uint8_t status = radio_read(CC1101_STATUS_RSSI, &raw, 1);
    if((status & 0xF0) != 0x10) radio_errors |= ErrState; /* 0 = ready, 001 = receiving */
    return (raw >= 128 ? (int)raw - 256 : (int)raw) / 2 - 74;
}

static void frequency_bytes(uint32_t frequency, uint8_t* out) {
    uint32_t word = (uint32_t)(((uint64_t)frequency << 16) / 26000000ull);
    out[0] = word >> 16;
    out[1] = word >> 8;
    out[2] = word;
}

typedef struct {
    uint8_t frequency[3]; /* FREQ2, FREQ1, FREQ0 */
    uint8_t calibration[3]; /* FSCAL3, FSCAL2, FSCAL1 */
} Hop;

typedef struct {
    int rssi[2];
    uint8_t errors;
    uint8_t marc; /* detailed radio state after the last read, 0x0D = receiving */
    uint8_t back[6]; /* frequency and calibration as read back from the radio */
} Reading;

static size_t scan_count(const App* app) {
    return app->wide ? CH_COUNT : CH_SHORT;
}

/* Calibrate every channel once, so that a hop only needs a few short writes */
static void scan_prepare(App* app, Hop* hops) {
    furi_hal_subghz_load_custom_preset(preset);
    furi_hal_subghz_set_frequency_and_path(channels[CH_SHORT / 2]);
    const uint8_t narrow = FILTER_102;
    const uint8_t manual = 0x08; /* no automatic calibration */
    radio_take();
    radio_write_singly(CC1101_MDMCFG4, &narrow, 1);
    radio_write_singly(CC1101_MCSM0, &manual, 1);
    for(size_t i = 0; i < CH_COUNT; i++) {
        Hop* hop = &hops[i];
        frequency_bytes(channels[i], hop->frequency);
        radio_errors = 0;
        radio_strobe(CC1101_STROBE_SIDLE);
        radio_write_singly(CC1101_FREQ2, hop->frequency, 3);
        radio_strobe(CC1101_STROBE_SCAL);
        furi_delay_us(CAL_US);
        radio_read_singly(CC1101_FSCAL3, hop->calibration, 3);
        if(i >= scan_count(app)) continue;

        uint8_t back[3];
        radio_read_singly(CC1101_FREQ2, back, 3);
        furi_string_printf(
            app->line,
            "CAL t_ms=%lu ch=%u freq_set=%02X,%02X,%02X freq_read=%02X,%02X,%02X fscal=%02X,%02X,%02X errors=%u %s",
            furi_get_tick() - app->start_tick,
            i + 1,
            hop->frequency[0],
            hop->frequency[1],
            hop->frequency[2],
            back[0],
            back[1],
            back[2],
            hop->calibration[0],
            hop->calibration[1],
            hop->calibration[2],
            radio_errors,
            memcmp(back, hop->frequency, 3) ? "DIFFERENT" :
            hop->calibration[2] == 0x3F     ? "NO_LOCK" :
                                              "ok");
        log_line(app);
    }
    radio_give();
}

/* Start receiving on a channel */
static void hop_start(const Hop* hop) {
    radio_errors = 0;
    radio_strobe(CC1101_STROBE_SIDLE);
    radio_write_singly(CC1101_FREQ2, hop->frequency, 3);
    radio_write_singly(CC1101_FSCAL3, hop->calibration, 3);
    radio_strobe(CC1101_STROBE_SRX);
}

/* Is the radio receiving, and with the settings it was given? */
static void hop_check(const Hop* hop, Reading* reading) {
    radio_read(CC1101_STATUS_MARCSTATE, &reading->marc, 1);
    reading->marc &= 0x1F;
    if(reading->marc != 0x0D) radio_errors |= ErrState;
    radio_read_singly(CC1101_FREQ2, reading->back, 3);
    radio_read_singly(CC1101_FSCAL3, &reading->back[3], 3);
    if(memcmp(reading->back, hop->frequency, 3)) radio_errors |= ErrRegs;
    if(memcmp(&reading->back[3], hop->calibration, 3)) radio_errors |= ErrRegs;
    reading->errors = radio_errors;
}

static void regs_line(App* app, size_t ch, const Hop* hop, const Reading* r) {
    const uint8_t* f = hop->frequency;
    const uint8_t* c = hop->calibration;
    const uint8_t* b = r->back;
    furi_string_printf(
        app->line,
        "REGS arm=scan ch=%u freq_set=%02X,%02X,%02X freq_read=%02X,%02X,%02X fscal_set=%02X,%02X,%02X fscal_read=%02X,%02X,%02X level=%d errors=%u",
        ch + 1,
        f[0],
        f[1],
        f[2],
        b[0],
        b[1],
        b[2],
        c[0],
        c[1],
        c[2],
        b[3],
        b[4],
        b[5],
        r->rssi[0],
        r->errors);
    log_line(app);
}

typedef struct {
    int best[CH_COUNT];
    uint32_t begin, last;
    uint32_t triggers; /* hops whose first read was above the trigger level */
    uint32_t confirmed; /* of those, hops whose second read was above it too */
    size_t channel; /* the strongest of those hops */
    Reading strongest;
} ScanEvent;

static void scan_event(App* app, const ScanEvent* event, size_t count, int threshold) {
    const int* best = event->best;
    size_t winner = 0;
    for(size_t i = 1; i < count; i++)
        if(best[i] > best[winner]) winner = i;
    uint32_t length = event->last - event->begin + 1;

    furi_mutex_acquire(app->mutex, FuriWaitForever);
    app->hits[winner]++;
    app->events++;
    app->last_peak = best[winner];
    app->last_ms = length;
    app->last_tick = furi_get_tick();
    furi_mutex_release(app->mutex);

    furi_string_printf(
        app->line,
        "SCAN t_ms=%lu ch=%u freq=%lu ms=%lu peaks=",
        event->begin - app->start_tick,
        winner + 1,
        channels[winner],
        length);
    for(size_t i = 0; i < count; i++)
        furi_string_cat_printf(app->line, i ? ",%d" : "%d", best[i]);
    furi_string_cat_printf(
        app->line,
        " threshold=%d triggers=%lu confirmed=%lu strongest_ch=%u reads=%d,%d",
        threshold,
        event->triggers,
        event->confirmed,
        event->channel + 1,
        event->strongest.rssi[0],
        event->strongest.rssi[1]);
    log_line(app);
    if(storage_file_is_open(app->file)) storage_file_sync(app->file);
    notification_message(app->notifications, &sequence_blink_green_10);
}

static void scan_run(App* app, uint32_t config_id) {
    Hop* hops = malloc(sizeof(Hop) * CH_COUNT);
    ScanEvent* event = malloc(sizeof(ScanEvent));
    memset(event, 0, sizeof(ScanEvent));
    const int threshold = app->threshold;
    const size_t count = scan_count(app);
    furi_string_printf(
        app->line,
        "MODE scan t_ms=%lu threshold=%d",
        furi_get_tick() - app->start_tick,
        threshold);
    log_line(app);
    scan_prepare(app, hops);
    uint32_t prepared = furi_get_tick();
    uint32_t sweeps = 0, bad = 0, rejected = 0;
    bool active = false;

    while(!app->stop && app->config_id == config_id) {
        int rssi[CH_COUNT];
        bool above = false;
        if(!active) {
            event->triggers = 0;
            event->confirmed = 0;
            event->strongest.rssi[0] = RSSI_FLOOR;
        }
        radio_take();
        for(size_t i = 0; i < count; i++) {
            Reading reading = {0};
            hop_start(&hops[i]);
            furi_delay_us(DWELL_US);
            rssi[i] = reading.rssi[0] = radio_rssi();
            bool hit = rssi[i] >= threshold;
            if(hit) {
                hop_check(&hops[i], &reading);
                reading.rssi[1] = radio_rssi(); /* about 0.1 ms later */
            } else if(i == sweeps % count) {
                hop_check(&hops[i], &reading); /* one channel per sweep, takes no time */
            }
            if(reading.errors) {
                /* The radio was not where it should be, so the level says nothing */
                if(bad++ < REGS_LINES) regs_line(app, i, &hops[i], &reading);
                if(hit) rejected++;
                rssi[i] = RSSI_FLOOR;
                hit = false;
            }
            if(hit) {
                above = true;
                event->triggers++;
                if(reading.rssi[1] >= threshold) event->confirmed++;
                if(rssi[i] > event->strongest.rssi[0]) {
                    event->strongest = reading;
                    event->channel = i;
                }
            }
        }
        radio_give();
        sweeps++;
        uint32_t now = furi_get_tick();

        furi_mutex_acquire(app->mutex, FuriWaitForever);
        for(size_t i = 0; i < count; i++) {
            app->level[i] = rssi[i];
            if(rssi[i] > app->peak[i]) app->peak[i] = rssi[i];
        }
        app->rejected = rejected;
        furi_mutex_release(app->mutex);

        if(above && !active) {
            active = true;
            event->begin = now;
            for(size_t i = 0; i < CH_COUNT; i++)
                event->best[i] = RSSI_FLOOR;
        }
        if(above) event->last = now;
        if(active) {
            for(size_t i = 0; i < count; i++)
                if(rssi[i] > event->best[i]) event->best[i] = rssi[i];
            if(now - event->last > SCAN_GAP || now - event->begin > 2000) {
                scan_event(app, event, count, threshold);
                active = false;
            }
        } else if(now - prepared > 60000) {
            scan_prepare(app, hops); /* follow temperature drift */
            prepared = furi_get_tick();
        }
        furi_delay_tick(1);
    }
    furi_hal_subghz_idle();
    furi_string_printf(
        app->line,
        "SCANNED t_ms=%lu sweeps=%lu bad_hops=%lu rejected_hits=%lu",
        furi_get_tick() - app->start_tick,
        sweeps,
        bad,
        rejected);
    log_line(app);
    if(storage_file_is_open(app->file)) storage_file_sync(app->file);
    free(event);
    free(hops);
}

/* ---------- radio, listen mode ---------- */

static void capture_callback(bool level, uint32_t duration, void* context) {
    App* app = context;
    if(app->frozen) return;
    if(duration > 0x7FFF) duration = 0x7FFF;
    uint32_t head = app->head;
    app->ring[head & RING_MASK] = (uint16_t)(duration | (level ? 0x8000u : 0u));
    app->head = head + 1;
}

static void listen_save(
    App* app,
    size_t channel,
    uint32_t first,
    uint32_t begin,
    size_t trace_start,
    size_t trace_count,
    uint32_t above_ms,
    int peak,
    bool manual) {
    app->frozen = true;
    uint32_t end = app->head;
    if(end - first > RING_SIZE) first = end - RING_SIZE;

    furi_mutex_acquire(app->mutex, FuriWaitForever);
    uint32_t number = ++app->saved;
    if(!manual) {
        app->last_peak = peak;
        app->last_ms = above_ms;
        app->last_tick = furi_get_tick();
    }
    furi_mutex_release(app->mutex);

    furi_string_printf(
        app->line,
        "EVENT n=%lu t_ms=%lu ch=%u freq=%lu threshold=%d peak=%d above_ms=%lu pulses=%lu%s",
        number,
        begin - app->start_tick,
        channel + 1,
        channels[channel],
        app->threshold,
        peak,
        above_ms,
        end - first,
        manual ? " manual" : "");
    FURI_LOG_I(TAG, "%s", furi_string_get_cstr(app->line));
    furi_string_cat_printf(app->line, "\n");
    if(trace_count) {
        furi_string_cat_printf(app->line, "RSSI_ms:");
        for(size_t i = 0; i < trace_count; i++)
            furi_string_cat_printf(app->line, " %d", app->trace[(trace_start + i) % TRACE_MAX]);
        furi_string_cat_printf(app->line, "\n");
    }
    for(uint32_t i = first; i != end; i++) {
        if((i - first) % 256 == 0) {
            if(i != first) furi_string_cat_printf(app->line, "\n");
            file_flush_line(app);
            furi_string_cat_printf(app->line, "RAW_us:");
        }
        uint16_t value = app->ring[i & RING_MASK];
        int duration = value & 0x7FFF;
        furi_string_cat_printf(app->line, " %d", (value & 0x8000) ? duration : -duration);
    }
    furi_string_cat_printf(app->line, "\nEND\n");
    file_flush_line(app);
    if(storage_file_is_open(app->file)) storage_file_sync(app->file);
    app->frozen = false;
    notification_message(app->notifications, &sequence_blink_green_10);
}

static void listen_run(App* app, uint32_t config_id) {
    size_t channel = app->cursor;
    furi_hal_subghz_load_custom_preset(preset);
    furi_hal_subghz_set_frequency_and_path(channels[channel]);
    app->head = 0;
    app->frozen = false;
    app->snapshot = false;
    furi_hal_subghz_start_async_rx(capture_callback, app);

    uint32_t history[PRE_TICKS] = {0};
    uint32_t slot = 0;
    bool active = false;
    uint32_t first = 0, begin = 0, last = 0;
    size_t trace_count = 0;
    int peak = RSSI_FLOOR;
    uint32_t recent = 0; /* levels kept in the trace while nothing is being recorded */
    uint32_t polls = 0, above = 0;
    int32_t sum = 0;
    int lowest = 127, highest = RSSI_FLOOR;
    furi_string_printf(
        app->line,
        "MODE listen t_ms=%lu ch=%u threshold=%d",
        furi_get_tick() - app->start_tick,
        channel + 1,
        app->threshold);
    log_line(app);
    furi_delay_ms(SETTLE_MS); /* let the receiver settle before the first trigger */

    while(!app->stop && app->config_id == config_id) {
        furi_delay_tick(1);
        uint32_t now = furi_get_tick();
        int rssi = (int)furi_hal_subghz_get_rssi();
        app->now_rssi = rssi;
        polls++;
        sum += rssi;
        if(rssi >= app->threshold) above++;
        if(rssi < lowest) lowest = rssi;
        if(rssi > highest) highest = rssi;
        uint32_t oldest = history[slot % PRE_TICKS];
        history[slot % PRE_TICKS] = app->head;
        slot++;

        if(!active && rssi >= app->threshold) {
            active = true;
            first = slot > PRE_TICKS ? oldest : 0;
            begin = now;
            trace_count = 0;
            peak = RSSI_FLOOR;
        }
        if(active) {
            if(rssi >= app->threshold) last = now;
            if(rssi > peak) peak = rssi;
            if(trace_count < TRACE_MAX) app->trace[trace_count++] = (int8_t)rssi;
            if(now - last > HANG_MS || trace_count == TRACE_MAX ||
               app->head - first > RING_SIZE - 1024u) {
                listen_save(
                    app, channel, first, begin, 0, trace_count, last - begin + 1, peak, false);
                active = false;
                recent = 0;
                for(size_t i = 0; i < PRE_TICKS; i++)
                    history[i] = app->head;
                slot = PRE_TICKS;
            }
        } else if(app->snapshot) {
            app->snapshot = false;
            uint32_t head = app->head;
            /* The strongest level in the kept trace, about the last 600 ms */
            size_t kept = recent < TRACE_MAX ? recent : TRACE_MAX;
            int strongest = rssi;
            for(size_t i = 0; i < kept; i++)
                if(app->trace[i] > strongest) strongest = app->trace[i];
            listen_save(
                app,
                channel,
                head > 8000u ? head - 8000u : 0,
                now,
                recent < TRACE_MAX ? 0 : recent % TRACE_MAX,
                kept,
                0,
                strongest,
                true);
            recent = 0;
            for(size_t i = 0; i < PRE_TICKS; i++)
                history[i] = app->head;
            slot = PRE_TICKS;
        } else {
            app->trace[recent++ % TRACE_MAX] = (int8_t)rssi;
        }
    }
    furi_hal_subghz_stop_async_rx();
    furi_string_printf(
        app->line,
        "LISTEN t_ms=%lu ch=%u freq=%lu threshold=%d reads=%lu above=%lu min=%d mean=%d max=%d",
        furi_get_tick() - app->start_tick,
        channel + 1,
        channels[channel],
        app->threshold,
        polls,
        above,
        lowest,
        polls ? (int)(sum / (int32_t)polls) : 0,
        highest);
    log_line(app);
    if(storage_file_is_open(app->file)) storage_file_sync(app->file);
}

/* ---------- radio, packet mode ---------- */

/* The radio finds the bits itself and puts them in its 64 byte buffer without waiting for a
 * preamble or sync word. The true speed is 76.8 kbit/s. */
typedef struct {
    uint32_t rate;
    uint8_t fsctrl1, mdmcfg4, mdmcfg3, deviatn;
} Profile;

static const Profile profiles[] = {
    {76800, 0x08, 0x7B, 0x83, 0x42}, /* 232 kHz filter, 32 kHz deviation: the true speed */
};

static void packets_setup(size_t channel, const Profile* p) {
    const uint8_t setup[] = {
        CC1101_FIFOTHR,  0x07, CC1101_PKTCTRL1, 0x00,       CC1101_PKTCTRL0, 0x02, /* endless */
        CC1101_FSCTRL1,  p->fsctrl1, CC1101_MDMCFG4, p->mdmcfg4, CC1101_MDMCFG3, p->mdmcfg3,
        CC1101_MDMCFG2,  0x10, /* GFSK, no preamble or sync word */
        CC1101_MDMCFG1,  0x22, CC1101_MDMCFG0,  0xF8,       CC1101_DEVIATN,  p->deviatn,
        CC1101_MCSM1,    0x0C, CC1101_MCSM0,    0x18,       CC1101_FOCCFG,   0x1D,
        CC1101_BSCFG,    0x1C, CC1101_AGCCTRL2, 0xC7,       CC1101_AGCCTRL1, 0x00,
        CC1101_AGCCTRL0, 0xB2, CC1101_FREND1,   0xB6,       CC1101_FREND0,   0x10,
        0x00,            0x00, /* end, then the power table: all zeros on purpose */
        0x00,            0x00, 0x00,            0x00,       0x00,            0x00,
        0x00,            0x00};
    furi_hal_subghz_load_custom_preset(setup);
    furi_hal_subghz_set_frequency_and_path(channels[channel]);
}

static void packets_restart(void) {
    radio_strobe(CC1101_STROBE_SIDLE);
    radio_strobe(CC1101_STROBE_SFRX);
    radio_strobe(CC1101_STROBE_SRX);
}

/* Bytes waiting in the radio. Read until two answers agree, see TI's errata note. */
static uint8_t packets_waiting(void) {
    uint8_t count = 0, again = 0;
    radio_read(CC1101_STATUS_RXBYTES, &count, 1);
    for(size_t i = 0; i < 4; i++) {
        radio_read(CC1101_STATUS_RXBYTES, &again, 1);
        if(again == count) break;
        count = again;
    }
    return count;
}

/* Never fetch more than the radio can hold, whatever it answered: more than 64
 * would be written past the end of rx. */
static void packets_fetch(uint8_t* ring, uint32_t* head, size_t size) {
    const FuriHalSpiBusHandle* bus = &furi_hal_spi_bus_handle_subghz;
    uint8_t tx[FIFO_SIZE + 1] = {CC1101_FIFO | CC1101_READ | CC1101_BURST};
    uint8_t rx[FIFO_SIZE + 1] = {0};
    if(size > FIFO_SIZE) size = FIFO_SIZE;
    if(!size) return;
    radio_wait_ready(bus);
    furi_hal_spi_bus_trx(bus, tx, rx, size + 1, CC1101_TIMEOUT);
    /* A block read only ends when the select line goes up. Without this, the radio takes every
     * following command as a request for more data and answers nonsense. */
    radio_give();
    radio_take();
    for(size_t i = 1; i <= size; i++)
        ring[(*head)++ % (RING_SIZE * 2)] = rx[i];
}

static void packets_save(
    App* app,
    size_t channel,
    const Profile* profile,
    const uint8_t* ring,
    uint32_t first,
    uint32_t end,
    uint32_t begin,
    size_t trace_count,
    uint32_t above_ms,
    int peak,
    bool manual) {
    furi_mutex_acquire(app->mutex, FuriWaitForever);
    uint32_t number = ++app->saved;
    if(!manual) {
        app->last_peak = peak;
        app->last_ms = above_ms;
        app->last_tick = furi_get_tick();
    }
    furi_mutex_release(app->mutex);
    furi_string_printf(
        app->line,
        "PACKET n=%lu t_ms=%lu ch=%u freq=%lu rate=%lu threshold=%d peak=%d above_ms=%lu bytes=%lu%s",
        number,
        begin - app->start_tick,
        channel + 1,
        channels[channel],
        profile->rate,
        app->threshold,
        peak,
        above_ms,
        end - first,
        manual ? " manual" : "");
    log_line(app);
    furi_string_printf(app->line, "RSSI_ms:");
    for(size_t i = 0; i < trace_count; i++)
        furi_string_cat_printf(app->line, " %d", app->trace[i]);
    for(uint32_t i = first; i != end; i++) {
        if((i - first) % 64 == 0) {
            furi_string_cat_printf(app->line, "\n");
            file_flush_line(app);
            furi_string_cat_printf(app->line, "HEX: ");
        }
        furi_string_cat_printf(app->line, "%02X", ring[i % (RING_SIZE * 2)]);
    }
    furi_string_cat_printf(app->line, "\nEND\n");
    file_flush_line(app);
    if(storage_file_is_open(app->file)) storage_file_sync(app->file);
    notification_message(app->notifications, &sequence_blink_green_10);
}

/* Written to the card at once, so that it is still there if the Flipper crashes */
static void step_line(App* app, const char* text) {
    furi_string_printf(
        app->line, "STEP t_ms=%lu %s", furi_get_tick() - app->start_tick, text);
    log_line(app);
    if(storage_file_is_open(app->file)) storage_file_sync(app->file);
}

/* Format: D3 91 D3 91, then scrambled with the chip's standard sequence (PN9):
 * length, system 98, receiver (41 or 42), data, CRC-16/CCITT over the data. */
#define SYNC_WORD 0xD391D391u

static uint32_t packets_bit(const uint8_t* ring, uint32_t first, uint32_t index) {
    return (ring[(first + index / 8) % (RING_SIZE * 2)] >> (7 - index % 8)) & 1u;
}

static void packets_decode(App* app, const uint8_t* ring, uint32_t first, uint32_t end, uint32_t begin) {
    uint32_t total = (end - first) * 8, window = 0;
    for(uint32_t i = 0; i < total; i++) {
        window = window << 1 | packets_bit(ring, first, i);
        uint32_t wrong = window ^ SYNC_WORD;
        if(i < 31 || (wrong & (wrong - 1))) continue; /* one wrong bit is allowed */

        uint8_t data[24];
        size_t count = (total - i - 1) / 8;
        if(count > sizeof(data)) count = sizeof(data);
        uint32_t key = 0x1FF;
        for(size_t k = 0; k < count; k++) {
            uint32_t byte = 0;
            for(size_t b = 0; b < 8; b++)
                byte = byte << 1 | packets_bit(ring, first, i + 1 + k * 8 + b);
            data[k] = byte ^ key;
            for(size_t b = 0; b < 8; b++)
                key = key >> 1 | ((key ^ key >> 5) & 1u) << 8;
        }
        size_t length = count ? data[0] : 0;
        if(length < 5 || length + 1 > count) continue;

        uint32_t crc = 0xFFFF;
        for(size_t k = 3; k < length - 1; k++) {
            crc ^= (uint32_t)data[k] << 8;
            for(size_t b = 0; b < 8; b++)
                crc = (crc & 0x8000u ? crc << 1 ^ 0x1021u : crc << 1) & 0xFFFFu;
        }
        bool good = crc == ((uint32_t)data[length - 1] << 8 | data[length]);
        furi_string_printf(
            app->line,
            "MESSAGE t_ms=%lu system=%02X to=%02X data=",
            begin - app->start_tick,
            data[1],
            data[2]);
        for(size_t k = 3; k < length - 1; k++)
            furi_string_cat_printf(app->line, k > 3 ? ",%02X" : "%02X", data[k]);
        int value = length == 9 ? data[5] << 8 | data[6] : 0;
        furi_string_cat_printf(app->line, " value=%d crc=%s", value, good ? "ok" : "BAD");
        log_line(app);
        if(good && length == 9 && data[2] == 0x41) {
            furi_mutex_acquire(app->mutex, FuriWaitForever);
            app->messages++;
            snprintf(
                app->message,
                sizeof(app->message),
                "%02X %02X %02X %02X  %d.%02d",
                data[3],
                data[4],
                data[5],
                data[6],
                value / 100,
                value % 100);
            furi_mutex_release(app->mutex);
        }
        i += (length + 1) * 8;
        window = 0;
    }
}

typedef struct {
    uint32_t count; /* times the radio had to be restarted because it was stuck */
    uint8_t waiting, marc; /* how it looked then */
    uint32_t beat; /* time of the last ALIVE line */
    int strongest; /* level since then */
} Stalls;

/* Receive until one message is saved. Returns false when the mode was left instead. */
static bool packets_receive(
    App* app,
    uint32_t config_id,
    size_t channel,
    const Profile* profile,
    uint32_t* overflows,
    uint8_t* most,
    Stalls* stalls,
    bool first_time) {
    uint8_t* ring = (uint8_t*)app->ring;
    uint32_t head = 0;
    uint32_t history[PRE_TICKS] = {0};
    uint32_t slot = 0, first = 0, begin = 0, last = 0;
    size_t trace_count = 0;
    int peak = RSSI_FLOOR;
    bool active = false, manual = false;
    uint8_t answers[12] = {0}; /* the first answers to "bytes waiting", for the log */
    app->snapshot = false;

    packets_setup(channel, profile);
    if(first_time) step_line(app, "radio set up");
    app->packet_rate = profile->rate;
    radio_take();
    packets_restart();
    radio_give();
    uint32_t restarted = furi_get_tick();
    uint32_t last_data = restarted;
    while(!app->stop && app->config_id == config_id) {
        furi_delay_tick(1);
        uint32_t now = furi_get_tick();
        uint32_t oldest = history[slot % PRE_TICKS];
        history[slot % PRE_TICKS] = head;
        slot++;

        radio_take();
        uint8_t waiting = packets_waiting();
        if(waiting > *most) *most = waiting;
        if(slot <= sizeof(answers)) answers[slot - 1] = waiting;
        /* Bit 7 means that the buffer ran over. More than 64 is impossible: start over then too. */
        bool overflow = waiting > FIFO_SIZE;
        /* The last byte stays: the radio must not run empty while it is receiving */
        if(!overflow && waiting > 1) packets_fetch(ring, &head, waiting - 1);
        if(overflow) packets_fetch(ring, &head, waiting & 0x7F); /* the rest of what it had */
        /* The level is not valid at once: up to 1 ms for calibration and start, then settling */
        radio_errors = 0;
        int rssi = now - restarted < 3 ? RSSI_FLOOR : radio_rssi();
        /* Watchdog: bits always flow while the radio receives, also when nobody sends. No data
         * for 20 ms, or a radio that says it is not receiving, means that it got stuck. */
        if(waiting > 1) last_data = now;
        bool stuck = now - restarted > 5 && (now - last_data > 20 || (radio_errors & ErrState));
        if(stuck) {
            if(stalls->count < 5) {
                stalls->waiting = waiting;
                radio_read(CC1101_STATUS_MARCSTATE, &stalls->marc, 1);
            }
            stalls->count++;
        }
        if(overflow || stuck) packets_restart();
        radio_give();
        if(stuck) {
            restarted = last_data = furi_get_tick();
            rssi = RSSI_FLOOR;
        }
        if(now - stalls->beat >= 30000) {
            /* Every 30 s: is it still receiving, and what does it hear? */
            stalls->beat = now;
            furi_string_printf(
                app->line,
                "ALIVE t_ms=%lu rate=%lu level=%d strongest=%d waiting=%u bytes=%lu overflows=%lu stalls=%lu stall_waiting=%u stall_state=%02X",
                now - app->start_tick,
                profile->rate,
                rssi,
                stalls->strongest,
                waiting,
                head,
                *overflows,
                stalls->count,
                stalls->waiting,
                stalls->marc & 0x1F);
            log_line(app);
            if(storage_file_is_open(app->file)) storage_file_sync(app->file);
            stalls->strongest = RSSI_FLOOR;
        }
        if(rssi > stalls->strongest) stalls->strongest = rssi;
        app->now_rssi = rssi;
        if(first_time && slot == 30) {
            char text[80]; /* at most 19 + 12 * 4 */
            size_t used = 0;
            for(size_t i = 0; i < sizeof(answers); i++)
                used += snprintf(&text[used], sizeof(text) - used, i ? ",%u" : "receiving, waiting=%u", answers[i]);
            step_line(app, text);
        }

        if(!active && (rssi >= app->threshold || app->snapshot)) {
            manual = app->snapshot;
            active = true;
            first = slot > PRE_TICKS ? oldest : 0;
            begin = last = now;
            trace_count = 0;
            peak = RSSI_FLOOR;
        }
        if(active) {
            if(rssi >= app->threshold) last = now;
            if(rssi > peak) peak = rssi;
            if(trace_count < TRACE_MAX) app->trace[trace_count++] = (int8_t)rssi;
            if(now - last > PACKET_HANG_MS || now - begin > PACKET_MAX_MS || overflow) {
                furi_hal_subghz_idle();
                if(overflow) (*overflows)++;
                packets_save(
                    app,
                    channel,
                    profile,
                    ring,
                    first,
                    head,
                    begin,
                    trace_count,
                    last - begin + 1,
                    peak,
                    manual);
                packets_decode(app, ring, first, head, begin);
                if(storage_file_is_open(app->file)) storage_file_sync(app->file);
                return true;
            }
        } else if(overflow) {
            (*overflows)++;
            restarted = furi_get_tick();
        }
    }
    furi_hal_subghz_idle();
    return false;
}

static void packets_run(App* app, uint32_t config_id) {
    size_t channel = app->cursor;
    size_t profile = 0;
    uint32_t overflows = 0;
    uint8_t most = 0; /* highest answer to "bytes waiting", bit 7 = ran over */
    furi_string_printf(
        app->line,
        "MODE packets t_ms=%lu ch=%u threshold=%d",
        furi_get_tick() - app->start_tick,
        channel + 1,
        app->threshold);
    log_line(app);
    if(storage_file_is_open(app->file)) storage_file_sync(app->file); /* survives a crash */
    Stalls stalls = {.beat = furi_get_tick(), .strongest = RSSI_FLOOR};
    bool first_time = true;
    while(!app->stop && app->config_id == config_id) {
        if(packets_receive(
               app, config_id, channel, &profiles[profile], &overflows, &most, &stalls, first_time))
            profile = (profile + 1) % COUNT_OF(profiles);
        first_time = false;
    }
    furi_string_printf(
        app->line,
        "RECEIVED t_ms=%lu ch=%u saved=%lu overflows=%lu most_waiting=%u stalls=%lu",
        furi_get_tick() - app->start_tick,
        channel + 1,
        app->saved,
        overflows,
        most,
        stalls.count);
    log_line(app);
    if(storage_file_is_open(app->file)) storage_file_sync(app->file);
}

static int32_t worker(void* context) {
    App* app = context;
    file_open(app);
    while(!app->stop) {
        uint32_t config_id = app->config_id;
        if(app->mode == ModeScan)
            scan_run(app, config_id);
        else if(app->mode == ModePackets)
            packets_run(app, config_id);
        else
            listen_run(app, config_id);
    }
    furi_hal_subghz_sleep();
    if(storage_file_is_open(app->file)) storage_file_close(app->file);
    return 0;
}

/* ---------- screen and buttons ---------- */

static void draw_callback(Canvas* canvas, void* context) {
    App* app = context;
    char text[48];
    furi_mutex_acquire(app->mutex, FuriWaitForever);
    canvas_clear(canvas);
    canvas_set_font(canvas, FontSecondary);
    uint32_t ago = (furi_get_tick() - app->last_tick) / 1000;

    if(app->mode == ModeScan) {
        /* "!" means that hits were dropped because the radio was not set up right */
        snprintf(text, sizeof(text), "SCAN %d%s", app->threshold, app->rejected ? " !" : "");
        canvas_draw_str(canvas, 0, 8, text);
        canvas_draw_str_aligned(canvas, 80, 8, AlignRight, AlignBottom, "now");
        canvas_draw_str_aligned(canvas, 103, 8, AlignRight, AlignBottom, "max");
        canvas_draw_str_aligned(canvas, 127, 8, AlignRight, AlignBottom, "hits");
        size_t count = app->wide ? CH_COUNT : CH_SHORT;
        size_t top = app->cursor >= ROWS ? app->cursor - ROWS + 1 : 0;
        for(size_t row = 0; row < ROWS && top + row < count; row++) {
            size_t i = top + row;
            int y = 18 + (int)row * 9;
            uint32_t khz = channels[i] / 1000;
            snprintf(
                text,
                sizeof(text),
                "%c%u  %lu.%03lu",
                i == app->cursor ? '>' : ' ',
                i + 1,
                khz / 1000,
                khz % 1000);
            canvas_draw_str(canvas, 0, y, text);
            if(app->peak[i] > RSSI_FLOOR) {
                snprintf(text, sizeof(text), "%d", app->level[i]);
                canvas_draw_str_aligned(canvas, 80, y, AlignRight, AlignBottom, text);
                snprintf(text, sizeof(text), "%d", app->peak[i]);
                canvas_draw_str_aligned(canvas, 103, y, AlignRight, AlignBottom, text);
            }
            snprintf(text, sizeof(text), "%lux", app->hits[i]);
            canvas_draw_str_aligned(canvas, 127, y, AlignRight, AlignBottom, text);
        }
    } else {
        uint32_t khz = channels[app->cursor] / 1000;
        snprintf(
            text,
            sizeof(text),
            "%s %u  %lu.%03lu",
            app->mode == ModePackets ? "PACKETS" : "LISTEN",
            app->cursor + 1,
            khz / 1000,
            khz % 1000);
        canvas_draw_str(canvas, 0, 8, text);
        snprintf(text, sizeof(text), "Now %d  trigger %d dBm", app->now_rssi, app->threshold);
        canvas_draw_str(canvas, 0, 20, text);
        if(app->mode == ModePackets)
            snprintf(
                text, sizeof(text), "Thermostat: %lu messages", app->messages);
        else
            snprintf(text, sizeof(text), "Saved: %lu", app->saved);
        canvas_draw_str(canvas, 0, 31, text);
        if(app->last_tick) {
            snprintf(
                text,
                sizeof(text),
                "Last: %lu ms, %d dBm, %lu s ago",
                app->last_ms,
                app->last_peak,
                ago);
            canvas_draw_str(canvas, 0, 42, text);
        }
        canvas_draw_str(
            canvas,
            0,
            53,
            app->mode == ModePackets && app->message[0] ? app->message :
                                                          "Up/Dn trigger  L/R channel");
        canvas_draw_str(canvas, 0, 63, app->file_error ? "SD CARD ERROR" : "OK save now  Back scan");
    }
    furi_mutex_release(app->mutex);
}

static void input_callback(InputEvent* event, void* context) {
    App* app = context;
    furi_message_queue_put(app->input, event, 0);
}

/* Returns false when the app should close */
static bool handle_input(App* app, const InputEvent* event) {
    if(event->type != InputTypeShort && event->type != InputTypeRepeat &&
       event->type != InputTypeLong)
        return true;
    bool keep_running = true;
    furi_mutex_acquire(app->mutex, FuriWaitForever);
    size_t count = app->wide ? CH_COUNT : CH_SHORT;
    if(app->mode == ModeScan) {
        if(event->key == InputKeyUp) app->cursor = (app->cursor + count - 1u) % count;
        if(event->key == InputKeyDown) app->cursor = (app->cursor + 1u) % count;
        if(event->key == InputKeyLeft) {
            for(size_t i = 0; i < CH_COUNT; i++) {
                app->peak[i] = RSSI_FLOOR;
                app->hits[i] = 0;
            }
            app->events = 0;
        }
        if(event->key == InputKeyRight) {
            app->wide = !app->wide;
            if(!app->wide && app->cursor >= CH_SHORT) app->cursor = 0;
            app->config_id++;
        }
        if(event->key == InputKeyOk && event->type == InputTypeShort) {
            app->mode = ModeListen;
            app->last_tick = 0;
            app->config_id++;
        }
        if(event->key == InputKeyOk && event->type == InputTypeLong) {
            app->mode = ModePackets;
            app->threshold = -60; /* only what is close by starts a recording */
            app->last_tick = 0;
            app->config_id++;
        }
        if(event->key == InputKeyBack) keep_running = false;
    } else {
        if(event->key == InputKeyUp && app->threshold < -30) app->threshold += 5;
        if(event->key == InputKeyDown && app->threshold > -100) app->threshold -= 5;
        if(event->key == InputKeyLeft || event->key == InputKeyRight) {
            size_t step = event->key == InputKeyRight ? 1u : count - 1u;
            app->cursor = (app->cursor + step) % count;
            app->config_id++;
        }
        if(event->key == InputKeyOk && event->type == InputTypeShort) app->snapshot = true;
        if(event->key == InputKeyBack && event->type == InputTypeShort) {
            app->mode = ModeScan;
            app->config_id++;
        }
    }
    furi_mutex_release(app->mutex);
    return keep_running;
}

int32_t esbe_sniffer_app(void* p) {
    UNUSED(p);
    App* app = malloc(sizeof(App));
    memset(app, 0, sizeof(App));
    app->ring = malloc(RING_SIZE * sizeof(uint16_t));
    app->mutex = furi_mutex_alloc(FuriMutexTypeNormal);
    app->input = furi_message_queue_alloc(8, sizeof(InputEvent));
    app->line = furi_string_alloc();
    app->threshold = -80;
    app->wide = true; /* channel 10 is where the thermostat was heard */
    app->cursor = 9;
    app->now_rssi = RSSI_FLOOR;
    app->start_tick = furi_get_tick();
    for(size_t i = 0; i < CH_COUNT; i++)
        app->peak[i] = RSSI_FLOOR;

    app->storage = furi_record_open(RECORD_STORAGE);
    app->file = storage_file_alloc(app->storage);
    app->notifications = furi_record_open(RECORD_NOTIFICATION);
    Gui* gui = furi_record_open(RECORD_GUI);
    ViewPort* view_port = view_port_alloc();
    view_port_draw_callback_set(view_port, draw_callback, app);
    view_port_input_callback_set(view_port, input_callback, app);
    gui_add_view_port(gui, view_port, GuiLayerFullscreen);
    notification_message(app->notifications, &sequence_display_backlight_enforce_on);
    furi_hal_power_suppress_charge_enter();

    FuriThread* thread = furi_thread_alloc_ex("EsbeSnifferWorker", 6 * 1024, worker, app);
    furi_thread_set_priority(thread, FuriThreadPriorityHigh);
    furi_thread_start(thread);

    InputEvent event;
    bool running = true;
    while(running) {
        if(furi_message_queue_get(app->input, &event, 200) == FuriStatusOk)
            running = handle_input(app, &event);
        view_port_update(view_port);
    }

    app->stop = true;
    furi_thread_join(thread);
    furi_thread_free(thread);

    furi_hal_power_suppress_charge_exit();
    notification_message(app->notifications, &sequence_display_backlight_enforce_auto);
    view_port_enabled_set(view_port, false);
    gui_remove_view_port(gui, view_port);
    view_port_free(view_port);
    furi_record_close(RECORD_GUI);
    furi_record_close(RECORD_NOTIFICATION);
    storage_file_free(app->file);
    furi_record_close(RECORD_STORAGE);
    furi_string_free(app->line);
    furi_message_queue_free(app->input);
    furi_mutex_free(app->mutex);
    free(app->ring);
    free(app);
    return 0;
}
