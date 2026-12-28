/* Runs the real ESBE Monitor on a computer. Started by run.sh with messages.txt.
 * First the decoder with real messages, then the buttons and pages, and then the whole app against a
 * simulated radio, with one or two heating systems in range. */
#include "../flipper/esbe_monitor/esbe_monitor.c"

const FuriHalSpiBusHandle furi_hal_spi_bus_handle_subghz = {0};
const NotificationSequence sequence_blink_green_10 = 0, sequence_display_backlight_on = 0,
                           sequence_display_backlight_off = 0;

/* ---------- time, locks, screen ---------- */

static uint32_t tick = 1000;
static int locked;
uint32_t furi_get_tick(void) { return tick; }
int furi_mutex_acquire(FuriMutex* m, uint32_t t) { furi_check(!locked); locked = 1; return 0; }
int furi_mutex_release(FuriMutex* m) { furi_check(locked); locked = 0; return 0; }
void furi_hal_rtc_get_datetime(DateTime* d) {
    *d = (DateTime){2026, 12, 28, tick / 3600000 % 24, tick / 60000 % 60, tick / 1000 % 60};
}
static char screen[1024]; /* all text of the last page */
static void put(const char* s) {
    furi_check(strlen(s) <= 27);
    strcat(strcat(screen, s), "\n");
}
void canvas_clear(Canvas* c) { screen[0] = 0; }
void canvas_set_font(Canvas* c, int f) {}
void canvas_set_color(Canvas* c, int k) {}
void canvas_draw_line(Canvas* c, int a, int b, int d, int e) {
    furi_check(a >= 0 && d <= 127 && b >= 0 && b <= 63 && e >= 0 && e <= 63);
}
void canvas_draw_str(Canvas* c, int x, int y, const char* s) { furi_check(y <= 64); put(s); }
void canvas_draw_str_aligned(Canvas* c, int x, int y, int h, int v, const char* s) { furi_check(y <= 64); put(s); }
void canvas_draw_rbox(Canvas* c, int x, int y, int w, int h, int r) {}
void canvas_draw_rframe(Canvas* c, int x, int y, int w, int h, int r) {}
void canvas_draw_circle(Canvas* c, int x, int y, int r) {}

static void press_type(App* app, InputKey key, InputType type) {
    InputEvent event = {key, type};
    furi_check(handle_input(app, &event));
}
static void press(App* app, InputKey key) { press_type(app, key, InputTypeShort); }
static bool shows(App* app, Page page, const char* text) {
    Page before = app->page;
    app->page = page;
    draw_callback(NULL, app);
    app->page = before;
    return strstr(screen, text) != NULL;
}
static App* app_new(void) {
    App* app = calloc(1, sizeof(App));
    app->shown = calloc(1, sizeof(App));
    app->room = app->set = app->pending = app->system = -1;
    app->line = furi_string_alloc();
    return app;
}

/* ---------- files: only system.txt is kept, the log is thrown away ---------- */

static char card[8]; /* contents of system.txt, "" = no such file */
static int card_writes;
static bool is_system_file;
FuriString* furi_string_alloc(void) { return calloc(1, sizeof(FuriString)); }
int furi_string_printf(FuriString* s, const char* f, ...) { return 0; }
int furi_string_cat_printf(FuriString* s, const char* f, ...) { return 0; }
const char* furi_string_get_cstr(const FuriString* s) { return ""; }
size_t furi_string_size(const FuriString* s) { return 0; }
File* storage_file_alloc(Storage* s) { return calloc(1, sizeof(File)); }
void storage_file_free(File* f) { free(f); }
bool storage_simply_mkdir(Storage* s, const char* p) { return true; }
bool storage_file_is_open(File* f) { return f != NULL; }
bool storage_file_sync(File* f) { return true; }
bool storage_file_close(File* f) { return true; }
bool storage_file_open(File* f, const char* path, int access, int mode) {
    is_system_file = strstr(path, "system.txt") != NULL;
    return !is_system_file || access == FSAM_WRITE || card[0];
}
size_t storage_file_read(File* f, void* to, size_t n) {
    size_t have = strlen(card) < n ? strlen(card) : n;
    memcpy(to, card, have);
    return have;
}
size_t storage_file_write(File* f, const void* from, size_t n) {
    if(n) { /* the log lines are empty here */
        furi_check(is_system_file && n < sizeof(card));
        memcpy(card, from, n);
        card[n] = 0;
        card_writes++;
    }
    return n;
}
static bool light;
static int light_changes;
void notification_message(NotificationApp* a, const NotificationSequence* s) {
    if(s != &sequence_display_backlight_on && s != &sequence_display_backlight_off) return;
    light = s == &sequence_display_backlight_on;
    light_changes++;
}

/* ---------- radio: heating systems in range, and the CC1101 ---------- */

typedef struct {
    uint8_t id;
    int room, set;
    uint32_t phase; /* when in the minute the thermostat speaks */
    uint32_t from; /* silent before this */
    int asked, changed; /* by the Flipper */
} System;
static System systems[2];
static int system_total;

#define AIR_MS 64
static uint8_t air[AIR_MS][10]; /* bits on the air, 9.6 bytes per ms, rounded up to 10 */
static uint8_t rx_fifo[4096], tx_fifo[64];
static size_t rx_size, tx_size;
static bool packet_mode, receiving;
static uint32_t frames_sent;
static uint32_t first_sent;
static void (*every_ms)(App*);
static App* running;

static void scramble(const uint8_t* frame, uint8_t* out) {
    uint32_t key = 0x1FF;
    for(int i = 0; i < FRAME_SIZE; i++) {
        out[i] = frame[i] ^ key;
        for(int b = 0; b < 8; b++) key = key >> 1 | ((key ^ key >> 5) & 1u) << 8;
    }
}
static void answer_build(System* s, const uint8_t* frame, uint8_t* out) {
    bool question = frame[3] == 0x80;
    frame_build(out, s->id, 0x01, question ? 0x09 : 0xFE, question ? s->set : 0x1000);
    out[2] = ADDR_THERMO;
}
static void air_put(uint32_t at, const uint8_t* frame) { /* 18 bytes from the start of a ms */
    uint8_t bytes[20] = {0xAA, 0xAA, 0xAA, 0xAA, 0xD3, 0x91, 0xD3, 0x91};
    scramble(frame, &bytes[8]);
    memcpy(air[at % AIR_MS], bytes, 10);
    memcpy(air[(at + 1) % AIR_MS], &bytes[10], 10);
}
void furi_delay_tick(uint32_t n) {
    while(n--) {
        tick++;
        for(int i = 0; i < system_total; i++) {
            System* s = &systems[i];
            if(tick < s->from || tick % 60000 != s->phase) continue;
            uint8_t frame[FRAME_SIZE], answer[FRAME_SIZE];
            frame_build(frame, s->id, 0x81, 0x08, s->room);
            answer_build(s, frame, answer);
            air_put(tick, frame);
            air_put(tick + 5, answer);
        }
        if(!packet_mode && receiving) {
            memcpy(&rx_fifo[rx_size], air[tick % AIR_MS], 10);
            rx_size += 10;
        }
        for(int i = 0; i < 10; i++) air[tick % AIR_MS][i] = rand() >> 9; /* noise */
        if(every_ms) every_ms(running);
    }
}
void furi_delay_ms(uint32_t n) { furi_delay_tick(n); }
void furi_hal_spi_acquire(const FuriHalSpiBusHandle* b) {}
void furi_hal_spi_release(const FuriHalSpiBusHandle* b) {}
bool furi_hal_gpio_read(int p) { return false; }
FuriHalCortexTimer furi_hal_cortex_timer_get(uint32_t t) { return 0; }
bool furi_hal_cortex_timer_is_expired(FuriHalCortexTimer t) { return true; }
void furi_hal_subghz_load_custom_preset(const uint8_t* p) {
    packet_mode = false;
    for(; p[0]; p += 2) packet_mode |= p[0] == CC1101_MDMCFG2 && p[1] == 0x13;
    receiving = false;
}
uint32_t furi_hal_subghz_set_frequency_and_path(uint32_t f) { furi_check(f == 868950000); return f; }
void furi_hal_subghz_idle(void) { receiving = false; }
void furi_hal_subghz_sleep(void) {}
bool furi_hal_subghz_is_tx_allowed(uint32_t f) { return true; }

static void transmitted(void) {
    furi_check(packet_mode && tx_size == FRAME_SIZE && frame_good(tx_fifo) && tx_fifo[2] == ADDR_VALVE);
    if(!frames_sent++) first_sent = tick;
    for(int i = 0; i < system_total; i++) {
        System* s = &systems[i];
        if(s->id != tx_fifo[1]) continue;
        if(tx_fifo[3] == 0x81) {
            furi_check(tx_fifo[4] == 0x09);
            s->set = tx_fifo[5] << 8 | tx_fifo[6];
            s->changed++;
        } else {
            s->asked++;
        }
        answer_build(s, tx_fifo, rx_fifo);
        rx_size = FRAME_SIZE;
    }
}
bool furi_hal_spi_bus_tx(const FuriHalSpiBusHandle* b, const uint8_t* tx, size_t n, uint32_t t) {
    if(*tx == CC1101_STROBE_SFRX) rx_size = 0;
    if(*tx == CC1101_STROBE_SFTX) tx_size = 0;
    if(*tx == CC1101_STROBE_SRX) receiving = true;
    if(*tx == CC1101_STROBE_STX) transmitted();
    return true;
}
bool furi_hal_spi_bus_trx(const FuriHalSpiBusHandle* b, const uint8_t* tx, uint8_t* rx, size_t n, uint32_t t) {
    rx[0] = 0x10; /* receiving */
    if(tx[0] == CC1101_FIFO) {
        furi_check(n == 2 && tx_size < sizeof(tx_fifo));
        tx_fifo[tx_size++] = tx[1];
    } else if(tx[0] == (CC1101_FIFO | CC1101_READ | CC1101_BURST)) {
        furi_check(n - 1 <= rx_size);
        memcpy(&rx[1], rx_fifo, n - 1);
        memmove(rx_fifo, &rx_fifo[n - 1], rx_size -= n - 1);
    } else if(tx[0] == (CC1101_STATUS_RXBYTES | CC1101_READ | CC1101_BURST)) {
        rx[1] = rx_size > FIFO_SIZE ? 0x80 | FIFO_SIZE : rx_size;
    } else {
        rx[1] = (uint8_t)((-100 + 74) * 2); /* quiet */
    }
    return true;
}

/* ---------- the whole app for a while ---------- */

static uint32_t run_end;
static void (*user)(App*); /* what the user does, called every ms */
static void app_ms(App* app) {
    if(tick % 200 == 0 && !locked) pending_check(app);
    if(user) user(app);
    if(tick >= run_end) app->stop = true;
}
static App* run(uint32_t seconds, void (*what)(App*)) {
    App* app = app_new();
    app->file = calloc(1, sizeof(File));
    running = app;
    frames_sent = first_sent = 0;
    for(int i = 0; i < system_total; i++) systems[i].asked = systems[i].changed = 0;
    tick = 1000;
    run_end = tick + seconds * 1000;
    user = what;
    every_ms = app_ms;
    worker(app);
    every_ms = NULL;
    return app;
}
static void at(uint32_t second, void (*what)(App*), App* app) { if(tick == second * 1000) what(app); }

static void look_before_sure(App* app) {
    furi_check(!app->sure && shows(app, PageMain, "Finding your system..."));
    press(app, InputKeyOk); press(app, InputKeyUp); /* must not do anything yet */
    furi_check(app->job == JobNone && app->pending < 0);
}
static void refuse_change(App* app) { /* neither the buttons nor the worker may change anything yet */
    press(app, InputKeyUp);
    furi_check(app->job == JobNone && app->pending < 0);
    app->job = JobSet;
    app->job_value = 2000;
}
static void look_checking(App* app) {
    furi_check(app->system == 0x5A && !app->sure && app->room == 2000 && app->set == 1935);
    furi_check(shows(app, PageMain, "System 5A, checking 41 s") && shows(app, PageRadio, "System 5A? OK = yours"));
    refuse_change(app);
}
static void warmer(App* app) { press(app, InputKeyUp); press(app, InputKeyUp); }
static void user_one(App* app) { at(10, look_before_sure, app); at(45, look_checking, app); at(150, warmer, app); }

static void see_two(App* app) {
    furi_check(!app->sure && app->system_count == 2 && shows(app, PageMain, "2 systems: go to Radio"));
    furi_check(shows(app, PageRadio, "5A (1 of 2)? OK = yours") && app->room == 2000 && app->set == 1800);
    refuse_change(app);
}
static void choose_second(App* app) {
    app->page = PageRadio;
    press(app, InputKeyDown);
    furi_check(shows(app, PageRadio, "98 (2 of 2)? OK = yours") && app->room == 2123 && !app->sure);
    press(app, InputKeyOk);
    furi_check(app->sure && shows(app, PageRadio, "System 98 (2 of 2)"));
    app->page = PageMain;
}
static void look_away(App* app) { /* a change that is waiting must not follow to another system */
    press(app, InputKeyUp);
    furi_check(app->pending >= 0);
    app->page = PageRadio;
    press(app, InputKeyUp);
    furi_check(!app->sure && app->system == 0x5A && app->pending < 0 && app->job == JobNone);
    app->page = PageMain;
}
static void user_two(App* app) {
    at(100, see_two, app); at(300, choose_second, app); at(330, warmer, app); at(400, look_away, app);
}
static void user_quick(App* app) {
    if(tick != 40000) return;
    app->page = PageRadio;
    press(app, InputKeyOk);
}

static void test_systems(void) {
    /* One system: asked at once, but not changed until no other one has spoken for 65 s */
    systems[0] = (System){.id = 0x5A, .room = 2000, .set = 1935, .phase = 20000};
    system_total = 1;
    App* app = run(200, user_one);
    furi_check(app->sure && app->system == 0x5A && !strcmp(card, "5A\n") && card_writes == 1);
    furi_check(first_sent > 20000 && first_sent < 20500);
    furi_check(systems[0].asked == 2 && systems[0].changed == 1 && systems[0].set == 1935 + 18 && app->set == systems[0].set);
    furi_check(app->sent == 3 && app->answered == 3 && app->restarts < 10 && !app->damaged);
    printf("one system: found, asked %.2f s after it was heard, saved, set temperature changed\n", (first_sent - 20000) / 1000.0);

    /* The next time it asks at once */
    app = run(10, NULL);
    furi_check(app->sure && systems[0].asked == 1 && first_sent < 2000 && app->set == systems[0].set && card_writes == 1);
    printf("saved system: asked after %.1f s\n", (first_sent - 1000) / 1000.0);

    /* A saved system that is not in range: nobody else gets a message, and nobody else is shown */
    strcpy(card, "77\n");
    app = run(200, NULL);
    furi_check(app->system == 0x77 && systems[0].asked == 0 && app->room < 0 && app->system_count == 2 && !strcmp(card, "77\n"));
    printf("saved system out of range: the other one is left alone\n");

    /* Damaged file: as if there was none */
    strcpy(card, "x\n");
    app = run(10, NULL);
    furi_check(!app->sure && app->system < 0 && !frames_sent);

    /* The user doesn't have to wait */
    card[0] = 0;
    app = run(60, user_quick);
    furi_check(app->sure && systems[0].asked == 1 && !strcmp(card, "5A\n"));
    printf("OK on the radio page: no need to wait\n");

    /* Two systems: the first one is asked, nothing is changed until the user has chosen, and then only that one */
    card[0] = 0;
    systems[1] = (System){.id = 0x98, .room = 2123, .set = 1935, .phase = 50000};
    systems[0].set = 1800;
    system_total = 2;
    app = run(500, user_two);
    furi_check(first_sent < 20500 && systems[0].asked == 1 && systems[0].changed == 0 && systems[0].set == 1800);
    furi_check(systems[1].changed == 1 && systems[1].set == 1935 + 18 && !strcmp(card, "98\n"));
    printf("two systems: nothing changed until one was chosen, and never the other\n");

    /* The second one starts to speak while the first is being checked, at the last moment */
    card[0] = 0;
    systems[1].phase = 19000;
    systems[1].from = 60000;
    app = run(200, NULL);
    furi_check(!app->sure && systems[0].asked == 1 && !systems[0].changed && frames_sent == 1 && app->system_count == 2 && !card[0]);
    printf("second system at the last moment: nothing changed\n");
}

/* ---------- decoder, buttons, pages ---------- */

static App* test_real_messages(const char* path) {
    App* app = app_new();
    static char line[8192];
    uint32_t compared = 0, same = 0;
    FILE* in = fopen(path, "r");
    furi_check(in);
    while(fgets(line, sizeof(line), in)) {
        if(!strncmp(line, "PACKET", 6)) tick = 1000 + atoi(strstr(line, "t_ms=") + 5);
        system_check(app);
        if(strncmp(line, "HEX: ", 5)) continue;
        for(char* p = line + 5; p[0] > ' ' && p[1] > ' '; p += 2) {
            unsigned value;
            sscanf(p, "%2x", &value);
            for(int b = 7; b >= 0; b--) {
                uint32_t before = app->total;
                decoder_bit(app, value >> b & 1, -40);
                const uint8_t* f = app->decoder.bytes;
                if(app->total == before || f[2] != ADDR_VALVE) continue;
                uint8_t own[FRAME_SIZE];
                frame_build(own, app->system < 0 ? f[1] : app->system, f[3], f[4], f[5] << 8 | f[6]);
                compared++;
                same += !memcmp(own, f, FRAME_SIZE);
            }
        }
    }
    fclose(in);
    furi_check(app->total == 36 && app->damaged == 0 && compared == 18 && same == 18);
    furi_check(app->sure && app->system == 0x98 && app->system_count == 1 && app->set == 1935 && app->room == 2166);
    printf("real messages: 36 of 36 decoded, system 98 found, own messages identical to the thermostat's: 18 of 18\n");
    return app;
}

static void test_buttons(App* app) {
    app->job = JobNone;
    for(int i = 0; i < 3; i++) press(app, InputKeyUp);
    furi_check(shows(app, PageMain, "21.8") && shows(app, PageMain, "Sending in 5 s"));
    tick += 4900; pending_check(app); furi_check(app->job == JobNone);
    press_type(app, InputKeyUp, InputTypeRepeat);
    tick += 4900; pending_check(app); furi_check(app->job == JobNone);
    tick += 200; pending_check(app);
    furi_check(app->job == JobSet && app->job_value == 1935 + 4 * 9 && app->pending < 0);
    app->job = JobNone;
    press(app, InputKeyDown); press(app, InputKeyBack);
    furi_check(app->pending < 0);
    tick += 9000; pending_check(app); furi_check(app->job == JobNone);
    for(int i = 0; i < 500; i++) press_type(app, InputKeyUp, InputTypeRepeat);
    furi_check(app->pending == SET_MAX);
    for(int i = 0; i < 500; i++) press_type(app, InputKeyDown, InputTypeRepeat);
    furi_check(app->pending == SET_MIN);
    app->pending = -1;
    printf("buttons: sent 5 s after the last press, Back stops it, limits 5 to 30\n");
    for(app->page = 0; app->page < PageCount; app->page++) {
        draw_callback(NULL, app);
        printf("--- page %d\n%s", app->page, screen);
    }
}

static void test_light(App* app) {
    light_check(app, true); /* at the start */
    furi_check(light && light_changes == 1);
    tick += 9000; light_check(app, true); /* a button: the 10 s start over */
    tick += 9900; light_check(app, false); furi_check(light);
    tick += 200; light_check(app, false); furi_check(!light && light_changes == 2);
    tick += 60000; light_check(app, false); furi_check(!light && light_changes == 2);
    light_check(app, true); furi_check(light && light_changes == 3);
    printf("backlight: off 10 s after the last button, on with the next one\n");
}

int main(int argc, char** argv) {
    furi_check(argc == 2);
    App* app = test_real_messages(argv[1]);
    test_buttons(app);
    test_light(app);
    uint8_t out[EXTRA_BEACON_MAX_DATA_SIZE + 8];
    furi_check(beacon_build(app, 87, out) <= EXTRA_BEACON_MAX_DATA_SIZE);
    /* noise must not crash it or give messages */
    uint32_t before = app->total;
    for(long i = 0; i < 40000000; i++) decoder_bit(app, rand() >> 9 & 1, -100);
    furi_check(app->total == before);
    printf("40 million noise bits: no messages\n");
    test_systems();
    printf("ALL OK\n");
    return 0;
}
