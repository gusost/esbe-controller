/* ESBE Monitor - shows the room and set temperature of an ESBE CRB122 heating controller, and the
 * conversation between its room unit and its valve motor. Can also change the set temperature.
 *
 * It sends only two messages, both exact copies of what the room unit sends: a question for the
 * set temperature (as soon as it knows a system, or with OK) and a new set temperature (Up/Down,
 * 5 s after the last press). It finds the system by listening, and changes only the user's own:
 * see system_check(). Everything it knows is broadcast over Bluetooth in the BTHome format, which Home
 * Assistant finds by itself. Nobody can connect to it.
 *
 * Radio: 868.950 MHz, GFSK, 76.8 kbit/s. A message is alternating start bits, D3 91 D3 91, then
 * scrambled with the CC1101's standard sequence (PN9): length 9, system, receiver, 5 data bytes,
 * CRC-16/CCITT over the data. Data: command, register, value (2 bytes), check (all XOR to FF).
 * Temperatures are in 1/90 degree.
 */
#include <furi.h>
#include <furi_hal.h>
#include <gui/gui.h>
#include <input/input.h>
#include <notification/notification_messages.h>
#include <storage/storage.h>
#include <lib/drivers/cc1101_regs.h>

#define TAG         "EsbeMonitor"
#define VERSION     "2.3"
#define DATA_DIR    EXT_PATH("apps_data/esbe_monitor")
#define SYSTEM_FILE DATA_DIR "/system.txt" /* our system, two hexadecimal digits */
#define FREQUENCY   868950000
#define SYNC_WORD   0xD391D391u
#define FIFO_SIZE   64
#define HISTORY     40
#define ROWS        6
#define DATA_SIZE   5
#define SYSTEMS_MAX 8
#define LEARN_MS    65000 /* a room unit sends every 60 s, so by then all in range have been heard */
#define ADDR_VALVE  0x41 /* messages to the valve motor come from the thermostat */
#define ADDR_THERMO 0x42
#define REPLY_MS    60 /* a reply normally comes after 5 ms */
#define NO_LEVEL    (-128)

#define PER_DEGREE   90
#define STEP         9 /* 0.1 degree */
#define SET_MIN      (5 * PER_DEGREE)
#define SET_MAX      (30 * PER_DEGREE)
#define SEND_AFTER   5000 /* ms after the last press */
#define NOTE_MS      4000
#define LIGHT_MS     10000 /* backlight off after this long without a button */
#define TRIES        4
#define OUTPUT_POWER 0xC0 /* about 10 dBm. Allowed at 868.7-869.2 MHz: 14 dBm, 0.1 % of the time */

/* Status byte in the valve's answer. The manual: the thermostat's arrow blinks when the valve has
 * reached its end position. Seen: 30 with a blinking down arrow, 28 with a solid up arrow. */
#define STATUS_UP     0x08
#define STATUS_DOWN   0x10
#define STATUS_CLOSED 0x20 /* the valve is fully closed */

typedef enum {
    HeatUnknown,
    HeatUp,
    HeatDown,
    HeatHold,
} Heat;

typedef struct {
    uint32_t tick;
    uint8_t hour, minute, second;
    int8_t level;
    bool own; /* sent by this app */
    uint8_t system, to;
    uint8_t data[DATA_SIZE];
} Message;

typedef enum {
    JobNone,
    JobAsk, /* what is the set temperature? */
    JobSet, /* set it, then ask to make sure */
} Job;

typedef enum {
    PageMain,
    PageLive,
    PageBytes,
    PageHistory,
    PageRadio,
    PageCount,
} Page;

typedef struct {
    uint32_t window;
    bool collecting;
    uint32_t key; /* for unscrambling */
    uint8_t bytes[24];
    size_t bits;
} Decoder;

typedef struct App {
    struct App* shown; /* copy that the screen is drawn from */
    FuriMutex* mutex;
    FuriMessageQueue* input;
    NotificationApp* notifications;
    Storage* storage;
    File* file;
    FuriString* line;
    volatile bool stop;

    /* Set by the worker, protected by mutex */
    Message history[HISTORY]; /* ring */
    uint32_t total; /* messages so far */
    int system; /* the system that is shown, -1 = none yet */
    bool sure; /* it is the user's own: only then may the app change anything */
    uint8_t systems[SYSTEMS_MAX]; /* all that have been heard */
    size_t system_count;
    uint32_t system_tick; /* when the first one was heard */
    volatile bool system_save; /* to be written to the card */
    Message question; /* last from any thermostat */

    /* About the system that is shown */
    Message ask, reply; /* last from the thermostat, and the valve's answer to it */
    bool has_ask, has_reply;
    int room, set; /* 1/90 degree, -1 = not heard yet */
    Heat heat;
    bool closed;
    uint32_t damaged; /* checksum wrong */
    bool file_error;
    uint32_t sent, answered;
    volatile int level_now;
    char note[28]; /* shown for a few seconds */
    uint32_t note_tick;

    /* From the buttons to the worker, protected by mutex */
    volatile Job job;
    int job_value;
    int pending; /* new set temperature that is not sent yet, -1 = none */
    uint32_t pending_tick; /* last press */
    bool lit; /* backlight */
    uint32_t used_tick; /* last button */

    /* Only the worker */
    Decoder decoder;
    uint32_t written;
    uint32_t restarts;
    uint32_t restarts_full; /* of those: the radio's buffer ran over */

    /* Only the main thread */
    uint32_t beacon_total; /* messages when the broadcast was last changed */
    bool beacon, beacon_failed;
    Page page;
    uint32_t scroll;
} App;

/* ---------- what the messages mean ---------- */

static int value_of(const Message* m) {
    return m->data[2] << 8 | m->data[3];
}

static Heat heat_of(uint8_t status) {
    if(status & STATUS_UP) return HeatUp;
    if(status & STATUS_DOWN) return HeatDown;
    return HeatHold;
}

static bool is_ack(const Message* m) {
    return m->data[0] == 0x01 && m->data[1] == 0xFE;
}

/* 1/90 degree as text with one or two decimals */
static void temperature(char* text, size_t size, int value, bool two) {
    int scale = two ? 100 : 10;
    int rounded = (value * scale + 45) / 90;
    snprintf(text, size, two ? "%d.%02d" : "%d.%d", rounded / scale, rounded % scale);
}

static void meaning(const Message* m, char* text, size_t size, bool brief) {
    char temp[12];
    temperature(temp, sizeof(temp), value_of(m), true);
    uint8_t command = m->data[0], reg = m->data[1];
    if(is_ack(m)) {
        Heat heat = heat_of(m->data[2]);
        bool closed = m->data[2] & STATUS_CLOSED;
        const char* what = heat == HeatUp   ? (closed ? "starts opening" : "opening") :
                           heat == HeatDown ? (closed ? "fully closed" : "closing") :
                                              "holding";
        snprintf(text, size, brief ? "OK, %s" : "Got it, %s", what);
    } else if(command == 0x81 && reg == 0x08) {
        snprintf(text, size, brief ? "Room %s" : "Room is %s C", temp);
    } else if(command == 0x81 && reg == 0x09) {
        snprintf(text, size, brief ? "New set %s" : "New set temp: %s C", temp);
    } else if(command == 0x80 && reg == 0x09) {
        snprintf(text, size, "%s", brief ? "Set temp?" : "What is the set temp?");
    } else if(command == 0x80 && reg == 0x08) {
        snprintf(text, size, "%s", brief ? "Room temp?" : "What is the room temp?");
    } else if(command == 0x01 && reg == 0x09) {
        snprintf(text, size, brief ? "Set is %s" : "Set temp is %s C", temp);
    } else if(command == 0x01 && reg == 0x08) {
        snprintf(text, size, brief ? "Room is %s" : "Room temp is %s C", temp);
    } else {
        snprintf(text, size, "New: %02X %02X %02X %02X", command, reg, m->data[2], m->data[3]);
    }
}

/* ---------- which system is ours ---------- */

/* Take over what a message says. Call with the lock. */
static void message_use(App* app, const Message* m) {
    if(m->to == ADDR_VALVE) {
        app->ask = *m;
        app->has_ask = true;
        app->has_reply = false;
    } else if(m->to == ADDR_THERMO) {
        app->reply = *m;
        app->has_reply = true;
    }
    uint8_t command = m->data[0], reg = m->data[1];
    if(is_ack(m)) {
        app->heat = heat_of(m->data[2]);
        app->closed = m->data[2] & STATUS_CLOSED;
    } else if((command == 0x81 && !m->own) || command == 0x01) {
        if(reg == 0x08) app->room = value_of(m);
        if(reg == 0x09) app->set = value_of(m);
    }
}

/* Forget the values, and take those of this system from the messages so far. Call with the lock. */
static void system_show(App* app, uint8_t system) {
    app->system = system;
    app->room = app->set = app->pending = -1;
    app->job = JobNone;
    app->heat = HeatUnknown;
    app->closed = app->has_ask = app->has_reply = false;
    uint32_t kept = app->total < HISTORY ? app->total : HISTORY;
    for(uint32_t i = app->total - kept; i < app->total; i++)
        if(app->history[i % HISTORY].system == system) message_use(app, &app->history[i % HISTORY]);
}

/* A system counts when its thermostat has spoken and its valve has answered. Call with the lock. */
static void system_heard(App* app, const Message* m) {
    if(m->own) return;
    if(m->to == ADDR_VALVE) app->question = *m;
    if(m->to != ADDR_THERMO || app->question.to != ADDR_VALVE ||
       app->question.system != m->system || m->tick - app->question.tick > REPLY_MS)
        return;
    for(size_t i = 0; i < app->system_count; i++)
        if(app->systems[i] == m->system) return;
    if(app->system_count == SYSTEMS_MAX) return;
    if(!app->system_count) app->system_tick = m->tick;
    app->systems[app->system_count++] = m->system;
    if(app->system < 0) {
        system_show(app, m->system);
        app->job = JobAsk; /* only reads, so there is no need to be sure yet */
    }
}

/* From now on the app may change the system that is shown. Call with the lock. */
static void system_choose(App* app) {
    if(app->system < 0) return;
    app->sure = true;
    app->system_save = true;
    if(app->set < 0) app->job = JobAsk;
}

/* Never change a neighbour's: the system that was heard is only taken as the user's own if no other
 * one speaks for a whole round. With several, the user has to choose on the radio page. */
static void system_check(App* app) {
    if(app->sure || app->system_count != 1 || furi_get_tick() - app->system_tick < LEARN_MS) return;
    furi_mutex_acquire(app->mutex, FuriWaitForever);
    if(!app->sure) system_choose(app);
    furi_mutex_release(app->mutex);
}

/* Up/Down on the radio page: look at the next system. Nothing can be changed until OK is pressed. */
static void system_browse(App* app, int step) {
    if(app->system_count < 2) return;
    size_t index = 0;
    while(index < app->system_count && app->systems[index] != app->system)
        index++;
    system_show(app, app->systems[(index + app->system_count + step) % app->system_count]);
    app->sure = false;
}

/* ---------- decoder: one bit at a time, no level needed ---------- */

static void message_store(App* app, const uint8_t* bytes, int level, bool own) {
    Message m = {
        .tick = furi_get_tick(), .level = level, .own = own, .system = bytes[1], .to = bytes[2]};
    memcpy(m.data, &bytes[3], DATA_SIZE);
    DateTime now;
    furi_hal_rtc_get_datetime(&now);
    m.hour = now.hour;
    m.minute = now.minute;
    m.second = now.second;

    furi_mutex_acquire(app->mutex, FuriWaitForever);
    app->history[app->total % HISTORY] = m;
    app->total++;
    system_heard(app, &m);
    if(app->system < 0 || app->system == m.system) message_use(app, &m);
    furi_mutex_release(app->mutex);
}

#define FRAME_SIZE (5 + DATA_SIZE) /* length, system, receiver, data, checksum (2) */

static uint16_t frame_crc(const uint8_t* frame) {
    uint32_t crc = 0xFFFF;
    for(size_t k = 3; k < 3 + DATA_SIZE; k++) {
        crc ^= (uint32_t)frame[k] << 8;
        for(size_t i = 0; i < 8; i++)
            crc = (crc & 0x8000u ? crc << 1 ^ 0x1021u : crc << 1) & 0xFFFFu;
    }
    return crc;
}

static bool frame_good(const uint8_t* frame) {
    return frame[0] == FRAME_SIZE - 1 &&
           frame_crc(frame) == (frame[3 + DATA_SIZE] << 8 | frame[4 + DATA_SIZE]);
}

/* The same bytes as the room unit sends */
static void
    frame_build(uint8_t* frame, uint8_t system, uint8_t command, uint8_t reg, uint16_t value) {
    frame[0] = FRAME_SIZE - 1;
    frame[1] = system;
    frame[2] = ADDR_VALVE;
    frame[3] = command;
    frame[4] = reg;
    frame[5] = value >> 8;
    frame[6] = value;
    frame[7] = 0xFF ^ frame[3] ^ frame[4] ^ frame[5] ^ frame[6];
    uint16_t crc = frame_crc(frame);
    frame[8] = crc >> 8;
    frame[9] = crc;
}

static void decoder_finish(App* app, int level) {
    const uint8_t* b = app->decoder.bytes;
    if(frame_good(b)) {
        message_store(app, b, level, false);
    } else if(level > -90) {
        app->damaged++; /* weaker ones are most likely noise that looked like a start */
    }
}

static void decoder_bit(App* app, uint32_t bit, int level) {
    Decoder* d = &app->decoder;
    if(!d->collecting) {
        d->window = d->window << 1 | bit;
        uint32_t wrong = d->window ^ SYNC_WORD;
        if(wrong & (wrong - 1)) return; /* one wrong bit is allowed */
        d->collecting = true;
        d->key = 0x1FF;
        d->bits = 0;
        return;
    }
    size_t index = d->bits / 8;
    d->bytes[index] = d->bytes[index] << 1 | bit;
    if(++d->bits % 8) return;
    d->bytes[index] ^= d->key;
    for(size_t i = 0; i < 8; i++)
        d->key = d->key >> 1 | ((d->key ^ d->key >> 5) & 1u) << 8;
    /* The only length seen so far is 9: system, receiver, 5 data bytes, checksum */
    if(d->bytes[0] != 4 + DATA_SIZE) {
        d->collecting = false;
        d->window = 0;
    } else if(index == 4 + DATA_SIZE) {
        d->collecting = false;
        d->window = 0;
        decoder_finish(app, level);
    }
}

static void decoder_reset(App* app) {
    app->decoder.collecting = false;
    app->decoder.window = 0;
}

/* ---------- radio ---------- */

static void radio_take(void) {
    furi_hal_spi_acquire(&furi_hal_spi_bus_handle_subghz);
}

static void radio_give(void) {
    furi_hal_spi_release(&furi_hal_spi_bus_handle_subghz);
}

static void radio_wait_ready(const FuriHalSpiBusHandle* bus) {
    FuriHalCortexTimer timer = furi_hal_cortex_timer_get(2000);
    while(furi_hal_gpio_read(bus->miso) && !furi_hal_cortex_timer_is_expired(timer))
        ;
}

static void radio_strobe(uint8_t strobe) {
    const FuriHalSpiBusHandle* bus = &furi_hal_spi_bus_handle_subghz;
    radio_wait_ready(bus);
    furi_hal_spi_bus_tx(bus, &strobe, 1, CC1101_TIMEOUT);
}

/* Read a status register. Returns the status byte that comes with every answer. */
static uint8_t radio_status(uint8_t address, uint8_t* value) {
    const FuriHalSpiBusHandle* bus = &furi_hal_spi_bus_handle_subghz;
    uint8_t tx[2] = {address | CC1101_READ | CC1101_BURST, 0};
    uint8_t rx[2] = {0};
    radio_wait_ready(bus);
    furi_hal_spi_bus_trx(bus, tx, rx, sizeof(tx), CC1101_TIMEOUT);
    *value = rx[1];
    return rx[0];
}

static void radio_restart(void) {
    radio_strobe(CC1101_STROBE_SIDLE);
    radio_strobe(CC1101_STROBE_SFRX);
    radio_strobe(CC1101_STROBE_SRX);
}

static void radio_setup(void) {
    static const uint8_t setup[] = {
        CC1101_FIFOTHR,  0x07, CC1101_PKTCTRL1, 0x00, CC1101_PKTCTRL0, 0x02, /* endless */
        CC1101_FSCTRL1,  0x08, CC1101_MDMCFG4,  0x7B, CC1101_MDMCFG3,  0x83, /* 76.8 kbit/s */
        CC1101_MDMCFG2,  0x10, /* GFSK, no start marker: the decoder looks for it */
        CC1101_MDMCFG1,  0x22, CC1101_MDMCFG0,  0xF8, CC1101_DEVIATN,  0x42,
        CC1101_MCSM1,    0x0C, CC1101_MCSM0,    0x18, CC1101_FOCCFG,   0x1D,
        CC1101_BSCFG,    0x1C, CC1101_AGCCTRL2, 0xC7, CC1101_AGCCTRL1, 0x00,
        CC1101_AGCCTRL0, 0xB2, CC1101_FREND1,   0xB6, CC1101_FREND0,   0x10,
        0x00,            0x00, /* end, then the power table: all zeros on purpose */
        0x00,            0x00, 0x00,            0x00, 0x00,            0x00,
        0x00,            0x00};
    furi_hal_subghz_load_custom_preset(setup);
    furi_hal_subghz_set_frequency_and_path(FREQUENCY);
}

/* Bytes waiting in the radio. Read until two answers agree, see TI's errata note. */
static uint8_t radio_waiting(void) {
    uint8_t count = 0, again = 0;
    radio_status(CC1101_STATUS_RXBYTES, &count);
    for(size_t i = 0; i < 4; i++) {
        radio_status(CC1101_STATUS_RXBYTES, &again);
        if(again == count) break;
        count = again;
    }
    return count;
}

/* Never more than the radio can hold, whatever it answered. rx must have FIFO_SIZE + 1 bytes. */
static size_t radio_fetch(uint8_t* rx, size_t size) {
    const FuriHalSpiBusHandle* bus = &furi_hal_spi_bus_handle_subghz;
    uint8_t tx[FIFO_SIZE + 1] = {CC1101_FIFO | CC1101_READ | CC1101_BURST};
    if(size > FIFO_SIZE) size = FIFO_SIZE;
    if(!size) return 0;
    radio_wait_ready(bus);
    furi_hal_spi_bus_trx(bus, tx, rx, size + 1, CC1101_TIMEOUT);
    radio_give(); /* a block read only ends when the select line goes up */
    radio_take();
    return size;
}

/* ---------- sending ---------- */

/* The radio's own packet mode: it adds start bits, D3 91 D3 91 and the scrambling when sending,
 * switches to receiving by itself, and takes the answer apart in the same way. */
static void packet_setup(void) {
    static const uint8_t setup[] = {
        CC1101_FIFOTHR,  0x07, CC1101_SYNC1,    0xD3, CC1101_SYNC0,    0x91,
        CC1101_PKTLEN,   0x14, CC1101_PKTCTRL1, 0x00, CC1101_PKTCTRL0, 0x41, /* scrambled, length first */
        CC1101_FSCTRL1,  0x08, CC1101_MDMCFG4,  0x7B, CC1101_MDMCFG3,  0x83, /* 76.8 kbit/s */
        CC1101_MDMCFG2,  0x13, /* GFSK, marker twice */
        CC1101_MDMCFG1,  0x22, CC1101_MDMCFG0,  0xF8, CC1101_DEVIATN,  0x42,
        CC1101_MCSM1,    0x03, /* after sending: receive, after receiving: idle */
        CC1101_MCSM0,    0x18, CC1101_FOCCFG,   0x1D, CC1101_BSCFG,    0x1C,
        CC1101_AGCCTRL2, 0xC7, CC1101_AGCCTRL1, 0x00, CC1101_AGCCTRL0, 0xB2,
        CC1101_FREND1,   0xB6, CC1101_FREND0,   0x10, 0x00,            0x00,
        OUTPUT_POWER,    0x00, 0x00,            0x00, 0x00,            0x00,
        0x00,            0x00};
    furi_hal_subghz_load_custom_preset(setup);
    furi_hal_subghz_set_frequency_and_path(FREQUENCY);
}

/* Send one message and wait for the answer. Leaves the radio idle. */
static bool exchange(App* app, const uint8_t* frame, uint8_t* answer) {
    const FuriHalSpiBusHandle* bus = &furi_hal_spi_bus_handle_subghz;
    packet_setup();
    radio_take();
    radio_strobe(CC1101_STROBE_SIDLE);
    radio_strobe(CC1101_STROBE_SFRX);
    radio_strobe(CC1101_STROBE_SFTX);
    for(size_t i = 0; i < FRAME_SIZE; i++) { /* one by one: the bus is too fast for blocks */
        const uint8_t tx[2] = {CC1101_FIFO, frame[i]};
        uint8_t rx[2];
        radio_wait_ready(bus);
        furi_hal_spi_bus_trx(bus, tx, rx, sizeof(tx), CC1101_TIMEOUT);
    }
    radio_strobe(CC1101_STROBE_STX);
    radio_give();
    message_store(app, frame, NO_LEVEL, true);

    /* 1 ms calibration, 2 ms sending, and the answer is complete 5.5 ms after that */
    bool good = false;
    for(size_t ms = 0; ms < 20 && !good; ms++) {
        furi_delay_tick(1);
        radio_take();
        uint8_t waiting = radio_waiting(), raw = 0x80;
        if(waiting >= FRAME_SIZE && waiting <= FIFO_SIZE) {
            uint8_t rx[FIFO_SIZE + 1] = {0};
            radio_status(CC1101_STATUS_RSSI, &raw);
            radio_fetch(rx, FRAME_SIZE);
            memcpy(answer, &rx[1], FRAME_SIZE);
            good = frame_good(answer) && answer[1] == frame[1] && answer[2] == ADDR_THERMO;
            if(!good) ms = 20;
        }
        radio_give();
        if(good) message_store(app, answer, (raw >= 128 ? (int)raw - 256 : (int)raw) / 2 - 74, false);
    }
    furi_hal_subghz_idle();
    furi_mutex_acquire(app->mutex, FuriWaitForever);
    app->sent++;
    if(good) app->answered++;
    furi_mutex_release(app->mutex);
    return good;
}

static void note(App* app, const char* text) {
    furi_mutex_acquire(app->mutex, FuriWaitForever);
    snprintf(app->note, sizeof(app->note), "%s", text);
    app->note_tick = furi_get_tick();
    furi_mutex_release(app->mutex);
}

/* Ask for the set temperature. Returns -1 without an answer. */
static int job_ask(App* app, uint8_t system) {
    uint8_t frame[FRAME_SIZE], answer[FRAME_SIZE];
    frame_build(frame, system, 0x80, 0x09, 0xFFFF);
    for(size_t i = 0; i < TRIES && !app->stop; i++) {
        if(exchange(app, frame, answer) && answer[3] == 0x01 && answer[4] == 0x09)
            return answer[5] << 8 | answer[6];
        furi_delay_ms(150 + 70 * i);
    }
    return -1;
}

static void job_run(App* app, uint8_t system, Job job, int value) {
    if(!furi_hal_subghz_is_tx_allowed(FREQUENCY)) {
        note(app, "Firmware blocks sending");
        return;
    }
    if(job == JobAsk) {
        note(app, job_ask(app, system) < 0 ? "No answer from valve" : "Valve answered");
        return;
    }
    if(value < SET_MIN || value > SET_MAX) return;
    uint8_t frame[FRAME_SIZE], answer[FRAME_SIZE];
    frame_build(frame, system, 0x81, 0x09, value);
    bool received = false;
    for(size_t i = 0; i < TRIES && !received && !app->stop; i++) {
        received = exchange(app, frame, answer) && answer[3] == 0x01 && answer[4] == 0xFE;
        furi_delay_ms(150);
    }
    int now = job_ask(app, system); /* what counts is what the valve says it has */
    note(
        app,
        now == value ? "Valve has the new temp" :
        now >= 0     ? "Valve kept the old temp" :
        received     ? "Sent, but not confirmed" :
                       "No answer from valve");
}

/* ---------- file ---------- */

static void file_line(App* app) {
    FURI_LOG_I(TAG, "%s", furi_string_get_cstr(app->line));
    furi_string_cat_printf(app->line, "\n");
    if(!storage_file_is_open(app->file)) return;
    size_t size = furi_string_size(app->line);
    if(storage_file_write(app->file, furi_string_get_cstr(app->line), size) != size)
        app->file_error = true;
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
        "%s/log_%04u%02u%02u_%02u%02u%02u.txt",
        DATA_DIR,
        dt.year,
        dt.month,
        dt.day,
        dt.hour,
        dt.minute,
        dt.second);
    if(!storage_file_open(app->file, path, FSAM_WRITE, FSOM_CREATE_ALWAYS)) app->file_error = true;
    furi_string_printf(app->line, "ESBE Monitor " VERSION ", 868.950 MHz");
    file_line(app);
}

static int hex_digit(char c) {
    return c >= '0' && c <= '9' ? c - '0' :
           c >= 'A' && c <= 'F' ? c - 'A' + 10 :
           c >= 'a' && c <= 'f' ? c - 'a' + 10 :
                                  -1;
}

/* The system from last time, so that the app can ask for the set temperature right away */
static void system_load(App* app) {
    char text[2];
    File* file = storage_file_alloc(app->storage);
    bool good = storage_file_open(file, SYSTEM_FILE, FSAM_READ, FSOM_OPEN_EXISTING) &&
                storage_file_read(file, text, sizeof(text)) == sizeof(text) &&
                hex_digit(text[0]) >= 0 && hex_digit(text[1]) >= 0;
    storage_file_close(file);
    storage_file_free(file);
    if(!good) return;
    furi_mutex_acquire(app->mutex, FuriWaitForever);
    app->system = app->systems[0] = hex_digit(text[0]) << 4 | hex_digit(text[1]);
    app->system_count = 1;
    app->sure = true;
    app->job = JobAsk;
    furi_mutex_release(app->mutex);
}

static void system_store(App* app) {
    char text[4];
    app->system_save = false;
    snprintf(text, sizeof(text), "%02X\n", (uint8_t)app->system);
    File* file = storage_file_alloc(app->storage);
    if(!storage_file_open(file, SYSTEM_FILE, FSAM_WRITE, FSOM_CREATE_ALWAYS) ||
       storage_file_write(file, text, 3) != 3)
        app->file_error = true;
    storage_file_close(file);
    storage_file_free(file);
    furi_string_printf(app->line, "Our system is %02X", (uint8_t)app->system);
    file_line(app);
}

/* Written only when the air is quiet: the card is too slow to do it between message and reply */
static void file_messages(App* app) {
    while(app->written < app->total) {
        if(app->total - app->written > HISTORY) app->written = app->total - HISTORY;
        const Message* m = &app->history[app->written++ % HISTORY];
        char text[40];
        meaning(m, text, sizeof(text), false);
        furi_string_printf(
            app->line,
            "%02u:%02u:%02u %-10s %4d dBm  system %02X to %02X  %02X %02X %02X %02X %02X  %s",
            m->hour,
            m->minute,
            m->second,
            m->own               ? "FLIPPER" :
            m->to == ADDR_VALVE  ? "THERMOSTAT" :
            m->to == ADDR_THERMO ? "VALVE" :
                                   "OTHER",
            m->level,
            m->system,
            m->to,
            m->data[0],
            m->data[1],
            m->data[2],
            m->data[3],
            m->data[4],
            text);
        file_line(app);
    }
    if(storage_file_is_open(app->file)) storage_file_sync(app->file);
}

/* ---------- worker ---------- */

static int32_t worker(void* context) {
    App* app = context;
    file_open(app);
    system_load(app);
    radio_setup();
    radio_take();
    radio_restart();
    radio_give();

    uint8_t rx[FIFO_SIZE + 1];
    int8_t levels[4] = {NO_LEVEL, NO_LEVEL, NO_LEVEL, NO_LEVEL};
    uint32_t slot = 0;
    uint32_t restarted = furi_get_tick(), last_data = restarted, last_message = restarted;

    while(!app->stop) {
        furi_delay_tick(1);
        uint32_t now = furi_get_tick();
        radio_take();
        uint8_t waiting = radio_waiting();
        bool overflow = waiting > FIFO_SIZE;
        /* The last byte stays: the radio must not run empty while it is receiving */
        size_t size = overflow ? radio_fetch(rx, waiting & 0x7F) :
                      waiting > 1 ? radio_fetch(rx, waiting - 1) :
                                    0;
        /* The level is not valid at once after a restart */
        uint8_t raw = 0x80;
        bool receiving = true;
        if(now - restarted > 3) receiving = (radio_status(CC1101_STATUS_RSSI, &raw) & 0xF0) == 0x10;
        levels[slot++ % 4] = (raw >= 128 ? (int)raw - 256 : (int)raw) / 2 - 74 < NO_LEVEL ?
                                 NO_LEVEL :
                                 (raw >= 128 ? (int)raw - 256 : (int)raw) / 2 - 74;
        if(waiting > 1) last_data = now;
        bool stuck = now - restarted > 5 && (now - last_data > 20 || !receiving);
        if(overflow || stuck) radio_restart();
        radio_give();

        /* A message lasts 2 ms, so its level is the strongest of the last few reads */
        int level = NO_LEVEL;
        for(size_t i = 0; i < 4; i++)
            if(levels[i] > level) level = levels[i];
        uint32_t before = app->total;
        for(size_t i = 1; i <= size; i++)
            for(int b = 7; b >= 0; b--)
                decoder_bit(app, (rx[i] >> b) & 1u, level);
        if(app->total != before) last_message = now;

        if(overflow || stuck) {
            decoder_reset(app);
            app->restarts++;
            if(overflow) app->restarts_full++;
            restarted = last_data = furi_get_tick();
        }
        /* Send only when the air has been quiet for a while */
        /* No lock in the normal case: waiting for anything here makes the radio's buffer run over */
        app->level_now = level;
        system_check(app);
        bool quiet = level < -85 && now - last_message > REPLY_MS && now - restarted > 50;
        if(app->job != JobNone && quiet) {
            furi_mutex_acquire(app->mutex, FuriWaitForever);
            Job job = app->job;
            int value = app->job_value;
            int system = app->sure || job == JobAsk ? app->system : -1;
            app->job = JobNone;
            furi_mutex_release(app->mutex);
            if(system >= 0) job_run(app, system, job, value);
            radio_setup();
            radio_take();
            radio_restart();
            radio_give();
            decoder_reset(app);
            restarted = last_data = last_message = furi_get_tick();
            for(size_t i = 0; i < 4; i++)
                levels[i] = NO_LEVEL;
            continue;
        }
        if(app->system_save && now - last_message > REPLY_MS) system_store(app);
        if(app->written != app->total && now - last_message > REPLY_MS) {
            file_messages(app);
            notification_message(app->notifications, &sequence_blink_green_10);
        }
    }
    furi_hal_subghz_idle();
    furi_hal_subghz_sleep();
    file_messages(app);
    furi_string_printf(
        app->line,
        "Closed: %lu messages, %lu sent, %lu answered, %lu damaged, %lu radio restarts",
        app->total,
        app->sent,
        app->answered,
        app->damaged,
        app->restarts);
    file_line(app);
    if(storage_file_is_open(app->file)) storage_file_close(app->file);
    return 0;
}

/* ---------- Bluetooth broadcast ---------- */

/* BTHome version 2, not encrypted. The fields must be in the order of their numbers. */
static size_t beacon_build(const App* app, uint8_t battery, uint8_t* out) {
    size_t n = 0;
    out[n++] = 2; /* flags */
    out[n++] = 0x01;
    out[n++] = 0x06;
    size_t start = n++; /* length, filled in below */
    out[n++] = 0x16; /* data for a service */
    out[n++] = 0xD2; /* BTHome */
    out[n++] = 0xFC;
    out[n++] = 0x40; /* version 2 */
    out[n++] = 0x00; /* message number: Home Assistant skips repeats */
    out[n++] = app->total;
    out[n++] = 0x01; /* battery of the Flipper, percent */
    out[n++] = battery;
    /* Room, then set temperature, in 0.01 degree. Always both, so that they keep their names. */
    const int values[2] = {app->room, app->set};
    for(size_t i = 0; i < 2; i++) {
        int hundredths = (values[i] * 100 + 45) / 90;
        out[n++] = 0x02;
        out[n++] = hundredths;
        out[n++] = hundredths >> 8;
    }
    out[n++] = 0x0F; /* on = the valve is told to give more heat */
    out[n++] = app->heat == HeatUp;
    out[n++] = 0x11; /* on = open, off = fully closed */
    out[n++] = !app->closed;
    out[start] = n - start - 1;
    out[n++] = 5; /* name */
    out[n++] = 0x09;
    memcpy(&out[n], "ESBE", 4);
    return n + 4;
}

static void beacon_update(App* app) {
    uint8_t data[EXTRA_BEACON_MAX_DATA_SIZE];
    if(app->total == app->beacon_total) return;
    uint8_t battery = furi_hal_power_get_pct(); /* slow, so not while holding the lock */
    furi_mutex_acquire(app->mutex, FuriWaitForever);
    bool ready = app->sure && app->room >= 0 && app->set >= 0 && app->heat != HeatUnknown;
    bool changed = app->total != app->beacon_total;
    app->beacon_total = app->total;
    size_t size = ready && changed ? beacon_build(app, battery, data) : 0;
    furi_mutex_release(app->mutex);
    if(!size) return;
    if(!app->beacon) {
        if(furi_hal_bt_extra_beacon_is_active()) furi_hal_bt_extra_beacon_stop();
        GapExtraBeaconConfig config = {
            .min_adv_interval_ms = 500,
            .max_adv_interval_ms = 700,
            .adv_channel_map = GapAdvChannelMapAll,
            .adv_power_level = GapAdvPowerLevel_6dBm,
            .address_type = GapAddressTypeRandom,
        };
        /* Always the same address, so that Home Assistant recognises it. The highest two bits
         * have to be set for this type of address. */
        memcpy(config.address, furi_hal_version_get_ble_mac(), sizeof(config.address));
        config.address[0] |= 0xC0;
        config.address[5] |= 0xC0;
        config.address[2] ^= 0x5E;
        furi_hal_bt_extra_beacon_set_config(&config);
    }
    furi_hal_bt_extra_beacon_set_data(data, size);
    if(!app->beacon) {
        app->beacon = furi_hal_bt_extra_beacon_start();
        app->beacon_failed = !app->beacon;
        if(app->beacon_failed) app->beacon_total--; /* try again */
    }
}

/* ---------- screen and buttons ---------- */

static void draw_arrow(Canvas* canvas, int x, int y, Heat heat) {
    if(heat == HeatUp)
        for(int i = 0; i < 5; i++)
            canvas_draw_line(canvas, x - i, y - 6 + i, x + i, y - 6 + i);
    if(heat == HeatDown)
        for(int i = 0; i < 5; i++)
            canvas_draw_line(canvas, x - i, y - 1 - i, x + i, y - 1 - i);
    if(heat == HeatHold) canvas_draw_line(canvas, x - 4, y - 4, x + 4, y - 4);
}

static void draw_ago(char* text, size_t size, uint32_t tick) {
    uint32_t seconds = (furi_get_tick() - tick) / 1000;
    if(seconds < 100)
        snprintf(text, size, "%lu s ago", seconds);
    else
        snprintf(text, size, "%lu min ago", seconds / 60);
}

/* A frame with a title and a large temperature. Filled when the number is not sent yet. */
static void draw_card(Canvas* canvas, int x, const char* title, int value, bool filled) {
    char text[12];
    if(filled) {
        canvas_draw_rbox(canvas, x, 0, 62, 44, 5);
        canvas_set_color(canvas, ColorWhite);
    } else {
        canvas_draw_rframe(canvas, x, 0, 62, 44, 5);
    }
    canvas_set_font(canvas, FontSecondary);
    canvas_draw_str_aligned(canvas, x + 31, 11, AlignCenter, AlignBottom, title);
    if(value >= 0) {
        canvas_set_font(canvas, FontBigNumbers);
        temperature(text, sizeof(text), value, false);
        canvas_draw_str_aligned(canvas, x + 29, 36, AlignCenter, AlignBottom, text);
        canvas_draw_circle(canvas, x + 56, 20, 2); /* degree sign */
    } else {
        canvas_set_font(canvas, FontPrimary);
        canvas_draw_str_aligned(canvas, x + 31, 32, AlignCenter, AlignBottom, "...");
    }
    canvas_set_color(canvas, ColorBlack);
}

static void draw_main(Canvas* canvas, const App* app) {
    char text[40];
    uint32_t now = furi_get_tick();
    bool pending = app->pending >= 0;
    draw_card(canvas, 0, "Room", app->room, false);
    draw_card(canvas, 66, pending ? "New" : "Set", pending ? app->pending : app->set, pending);
    canvas_set_font(canvas, FontSecondary);
    if(pending) {
        uint32_t spent = now - app->pending_tick;
        uint32_t left = spent < SEND_AFTER ? (SEND_AFTER - spent + 999) / 1000 : 0;
        snprintf(text, sizeof(text), "Sending in %lu s", left);
        canvas_draw_str(canvas, 2, 59, text);
        canvas_draw_str_aligned(canvas, 126, 59, AlignRight, AlignBottom, "Back: stop");
        return;
    }
    if(app->note[0] && now - app->note_tick < NOTE_MS) {
        canvas_draw_str(canvas, 2, 59, app->note);
        return;
    }
    if(!app->sure) {
        uint32_t spent = now - app->system_tick;
        if(app->system < 0)
            snprintf(text, sizeof(text), "Finding your system...");
        else if(app->system_count > 1)
            snprintf(text, sizeof(text), "%u systems: go to Radio", (unsigned)app->system_count);
        else
            snprintf(
                text,
                sizeof(text),
                "System %02X, checking %lu s",
                app->system,
                spent < LEARN_MS ? (LEARN_MS - spent + 999) / 1000 : 0);
        canvas_draw_str(canvas, 2, 59, text);
        return;
    }
    if(app->heat == HeatUnknown) {
        canvas_draw_str(
            canvas, 2, 59, app->set < 0 ? "Asking the valve..." : "Waiting for room temp");
    } else {
        /* As on the thermostat: blinks when the valve is closed and can't lower the heat further */
        bool at_end = app->heat == HeatDown && app->closed;
        if(!at_end || now / 500 % 2) draw_arrow(canvas, 7, 60, app->heat);
        canvas_draw_str(
            canvas,
            17,
            59,
            at_end                  ? "Valve closed" :
            app->heat == HeatUp     ? "Valve opening" :
            app->heat == HeatDown   ? "Valve closing" :
                                      "Valve holds");
    }
    if(app->beacon) canvas_draw_str_aligned(canvas, 126, 59, AlignRight, AlignBottom, "BT");
}

static void draw_live(Canvas* canvas, const App* app) {
    char text[40];
    canvas_set_font(canvas, FontPrimary);
    canvas_draw_str(canvas, 0, 10, app->has_ask && app->ask.own ? "Flipper" : "Thermostat");
    canvas_draw_str(canvas, 0, 42, "Valve");
    canvas_draw_line(canvas, 0, 28, 127, 28);
    canvas_set_font(canvas, FontSecondary);
    if(app->has_ask) {
        draw_ago(text, sizeof(text), app->ask.tick);
        canvas_draw_str_aligned(canvas, 127, 10, AlignRight, AlignBottom, text);
        meaning(&app->ask, text, sizeof(text), false);
        canvas_draw_str(canvas, 0, 22, text);
    } else {
        canvas_draw_str(canvas, 0, 22, "Listening on 868.95 MHz");
    }
    if(app->has_reply) {
        snprintf(text, sizeof(text), "%d dBm", app->reply.level);
        canvas_draw_str_aligned(canvas, 127, 42, AlignRight, AlignBottom, text);
        meaning(&app->reply, text, sizeof(text), false);
        canvas_draw_str(canvas, 0, 54, text);
    } else if(app->has_ask) {
        canvas_draw_str(
            canvas, 0, 54, furi_get_tick() - app->ask.tick > REPLY_MS ? "No reply heard" : "...");
    }
}

static void draw_bytes(Canvas* canvas, const App* app) {
    char text[40];
    canvas_set_font(canvas, FontSecondary);
    for(int part = 0; part < 2; part++) {
        const Message* m = part ? &app->reply : &app->ask;
        bool known = part ? app->has_reply : app->has_ask;
        int y = part ? 41 : 9;
        canvas_draw_str(
            canvas, 0, y, part ? "Valve" : known && m->own ? "Flipper" : "Thermostat");
        if(!known) {
            canvas_draw_str(canvas, 0, y + 10, "nothing yet");
            continue;
        }
        const uint8_t* d = m->data;
        snprintf(text, sizeof(text), "%02X %02X %02X %02X %02X", d[0], d[1], d[2], d[3], d[4]);
        canvas_draw_str_aligned(canvas, 127, y, AlignRight, AlignBottom, text);
        const char* what = d[0] == 0x80 ? "asks" : d[0] == 0x81 ? "tells" : "answers";
        const char* reg = d[1] == 0x08 ? "room temp" : d[1] == 0x09 ? "set temp" : d[1] == 0xFE ? "received" : "?";
        snprintf(text, sizeof(text), "%02X %s   %02X %s", d[0], what, d[1], reg);
        canvas_draw_str(canvas, 0, y + 10, text);
        if(is_ack(m)) {
            Heat heat = heat_of(d[2]);
            snprintf(
                text,
                sizeof(text),
                "%02X %s%s%s",
                d[2],
                heat == HeatUp ? "up" : heat == HeatDown ? "down" : "hold",
                d[2] & STATUS_CLOSED ? ", valve closed" : "",
                d[2] & ~(STATUS_UP | STATUS_DOWN | STATUS_CLOSED) ? ", new bit" : "");
        } else if(d[0] == 0x80) {
            snprintf(text, sizeof(text), "FF FF no value");
        } else {
            char temp[12];
            temperature(temp, sizeof(temp), value_of(m), true);
            snprintf(text, sizeof(text), "%02X %02X = %d / 90 = %s", d[2], d[3], value_of(m), temp);
        }
        canvas_draw_str(canvas, 0, y + 20, text);
    }
}

static void draw_history(Canvas* canvas, const App* app) {
    char text[48], what[32];
    canvas_set_font(canvas, FontSecondary);
    if(!app->total) canvas_draw_str(canvas, 0, 9, "No messages yet");
    uint32_t kept = app->total < HISTORY ? app->total : HISTORY;
    for(uint32_t row = 0; row < ROWS && row + app->scroll < kept; row++) {
        const Message* m = &app->history[(app->total - 1 - row - app->scroll) % HISTORY];
        meaning(m, what, sizeof(what), true);
        snprintf(
            text,
            sizeof(text),
            "%02u:%02u:%02u %s %s",
            m->hour,
            m->minute,
            m->second,
            m->own                                         ? "F" :
            app->system >= 0 && m->system != app->system ? "?" : /* somebody else's */
            m->to == ADDR_VALVE                            ? "T" :
            m->to == ADDR_THERMO                           ? "V" :
                                                             "?",
            what);
        canvas_draw_str(canvas, 0, 9 + (int)row * 10, text);
    }
}

static void draw_radio(Canvas* canvas, const App* app) {
    char text[40];
    canvas_set_font(canvas, FontSecondary);
    snprintf(text, sizeof(text), "868.950 MHz  now %d dBm", app->level_now);
    canvas_draw_str(canvas, 0, 9, text);
    size_t index = 0;
    while(index < app->system_count && app->systems[index] != app->system)
        index++;
    if(app->system < 0)
        snprintf(text, sizeof(text), "System: none heard yet");
    else if(app->system_count < 2)
        snprintf(text, sizeof(text), app->sure ? "System %02X" : "System %02X? OK = yours", app->system);
    else
        snprintf(
            text,
            sizeof(text),
            app->sure ? "System %02X (%u of %u)" : "%02X (%u of %u)? OK = yours",
            app->system,
            (unsigned)index + 1,
            (unsigned)app->system_count);
    canvas_draw_str(canvas, 0, 20, text);
    snprintf(text, sizeof(text), "Heard %lu, damaged %lu", app->total, app->damaged);
    canvas_draw_str(canvas, 0, 31, text);
    snprintf(text, sizeof(text), "Sent %lu, answered %lu", app->sent, app->answered);
    canvas_draw_str(canvas, 0, 42, text);
    snprintf(
        text, sizeof(text), "Restarts %lu, buffer full %lu", app->restarts, app->restarts_full);
    canvas_draw_str(canvas, 0, 53, text);
    snprintf(
        text,
        sizeof(text),
        "Bluetooth %s, SD %s",
        app->beacon        ? "on" :
        app->beacon_failed ? "failed" :
                             "waiting",
        app->file_error ? "error" : "ok");
    canvas_draw_str(canvas, 0, 63, text);
}

/* Drawing takes several ms. The lock is only held for the copy, so that the worker never has to
 * wait for the screen: the radio holds only 7 ms of data. */
static void draw_callback(Canvas* canvas, void* context) {
    App* live = context;
    App* app = live->shown;
    furi_mutex_acquire(live->mutex, FuriWaitForever);
    memcpy(app, live, sizeof(App));
    furi_mutex_release(live->mutex);
    canvas_clear(canvas);
    if(app->page == PageMain) draw_main(canvas, app);
    if(app->page == PageLive) draw_live(canvas, app);
    if(app->page == PageBytes) draw_bytes(canvas, app);
    if(app->page == PageHistory) draw_history(canvas, app);
    if(app->page == PageRadio) draw_radio(canvas, app);
}

static void input_callback(InputEvent* event, void* context) {
    App* app = context;
    furi_message_queue_put(app->input, event, 0);
}

/* Up/Down on the main page. Nothing is sent before SEND_AFTER ms without a press. */
static void adjust(App* app, int step) {
    if(!app->sure) return;
    int value = app->pending >= 0 ? app->pending : app->set;
    if(value < 0) { /* not known yet: ask instead of guessing */
        app->job = JobAsk;
        return;
    }
    /* Whole tenths, also if the thermostat had set something in between */
    value = (value + STEP / 2) / STEP * STEP + step;
    app->pending = value < SET_MIN ? SET_MIN : value > SET_MAX ? SET_MAX : value;
    app->pending_tick = furi_get_tick();
}

/* Called several times a second: hand a new temperature to the worker when the time is up */
static void pending_check(App* app) {
    furi_mutex_acquire(app->mutex, FuriWaitForever);
    if(app->pending >= 0 && furi_get_tick() - app->pending_tick >= SEND_AFTER) {
        if(app->pending != app->set) {
            app->job = JobSet;
            app->job_value = app->pending;
            snprintf(app->note, sizeof(app->note), "Sending...");
            app->note_tick = furi_get_tick();
        }
        app->pending = -1;
    }
    furi_mutex_release(app->mutex);
}

/* Called several times a second. The firmware turns the backlight on with every button as well. */
static void light_check(App* app, bool used) {
    if(used) {
        if(!app->lit) notification_message(app->notifications, &sequence_display_backlight_on);
        app->lit = true;
        app->used_tick = furi_get_tick();
    } else if(app->lit && furi_get_tick() - app->used_tick >= LIGHT_MS) {
        notification_message(app->notifications, &sequence_display_backlight_off);
        app->lit = false;
    }
}

/* Returns false when the app should close */
static bool handle_input(App* app, const InputEvent* event) {
    bool keep_running = true;
    furi_mutex_acquire(app->mutex, FuriWaitForever);
    /* While a button is held, the wait starts over with every repeat and at the release */
    if(event->type == InputTypeRelease && app->pending >= 0 &&
       (event->key == InputKeyUp || event->key == InputKeyDown))
        app->pending_tick = furi_get_tick();
    if(event->type == InputTypeShort || event->type == InputTypeRepeat) {
        bool main = app->page == PageMain;
        uint32_t kept = app->total < HISTORY ? app->total : HISTORY;
        if(event->key == InputKeyBack && event->type == InputTypeShort) {
            if(app->pending >= 0)
                app->pending = -1;
            else
                keep_running = false;
        }
        if(event->key == InputKeyRight) app->page = (app->page + 1) % PageCount;
        if(event->key == InputKeyLeft) app->page = (app->page + PageCount - 1) % PageCount;
        if(main && event->key == InputKeyUp) adjust(app, STEP);
        if(main && event->key == InputKeyDown) adjust(app, -STEP);
        if(main && event->key == InputKeyOk && event->type == InputTypeShort &&
           app->pending < 0 && app->system >= 0)
            app->job = JobAsk;
        if(app->page == PageRadio && event->type == InputTypeShort) {
            if(event->key == InputKeyDown) system_browse(app, 1);
            if(event->key == InputKeyUp) system_browse(app, -1);
            if(event->key == InputKeyOk && !app->sure) system_choose(app);
        }
        if(app->page == PageHistory && event->key == InputKeyDown && app->scroll + ROWS < kept)
            app->scroll++;
        if(app->page == PageHistory && event->key == InputKeyUp && app->scroll) app->scroll--;
    }
    furi_mutex_release(app->mutex);
    return keep_running;
}

int32_t esbe_monitor_app(void* p) {
    UNUSED(p);
    App* app = malloc(sizeof(App));
    memset(app, 0, sizeof(App));
    app->shown = malloc(sizeof(App));
    app->room = app->set = app->pending = app->system = -1;
    app->mutex = furi_mutex_alloc(FuriMutexTypeNormal);
    app->input = furi_message_queue_alloc(8, sizeof(InputEvent));
    app->line = furi_string_alloc();
    app->storage = furi_record_open(RECORD_STORAGE);
    app->file = storage_file_alloc(app->storage);
    app->notifications = furi_record_open(RECORD_NOTIFICATION);
    Gui* gui = furi_record_open(RECORD_GUI);
    ViewPort* view_port = view_port_alloc();
    view_port_draw_callback_set(view_port, draw_callback, app);
    view_port_input_callback_set(view_port, input_callback, app);
    gui_add_view_port(gui, view_port, GuiLayerFullscreen);
    light_check(app, true);
    furi_hal_power_suppress_charge_enter();

    FuriThread* thread = furi_thread_alloc_ex("EsbeMonitorWorker", 6 * 1024, worker, app);
    furi_thread_set_priority(thread, FuriThreadPriorityHigh);
    furi_thread_start(thread);

    InputEvent event;
    bool running = true;
    while(running) {
        bool used = furi_message_queue_get(app->input, &event, 200) == FuriStatusOk;
        if(used) running = handle_input(app, &event);
        light_check(app, used);
        pending_check(app);
        beacon_update(app);
        view_port_update(view_port);
    }

    if(app->beacon) furi_hal_bt_extra_beacon_stop();
    app->stop = true;
    furi_thread_join(thread);
    furi_thread_free(thread);

    furi_hal_power_suppress_charge_exit();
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
    free(app->shown);
    free(app);
    return 0;
}
