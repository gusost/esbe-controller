/* Runs the real app code on a computer against a simulated radio.
 * Built by run.sh as simulate. ./simulate scan|listen|wrong|carrier|keys
 * ./simulate packets <seed> <bit/s> [nonsense]: short messages on channel 10, recorded in Packets mode.
 *   nonsense: the radio now and then gives impossible answers. The app must survive that.
 *   jam: every 3 s the radio stops filling its buffer without saying so. idle: it stops receiving.
 * ./simulate control <seed> <fault>: Scan, Listen with a lower trigger, Scan, with one planted
 * fault on channel 5: none|early|cal|regs|spi|ready|signal. A burst write stops the test, since the
 * real radio does not take them at 8 MHz. */
#include "../flipper/esbe_sniffer/esbe_sniffer.c"
#include <math.h>

static uint64_t now_us = 1000000, gen_us, end_us;
static App* sim_app;
static bool preset_loaded, async_on;
static uint32_t tuned;
static FuriHalSubGhzCaptureCallback capture; static void* capture_ctx;
static int level_now = 1; static double carry;

typedef struct { uint64_t start; uint32_t freq; int rssi; int nbits; uint8_t bits[600]; double bit_us; } Msg;
static double send_bit_us = 52.63;
static Msg msgs[64]; static int msg_count; static bool carrier;
#define BIT_US 52.63

static double rnd(void) { return (rand() + 1.0) / (RAND_MAX + 2.0); }
static uint16_t crc(const uint8_t* d, int n) {
    uint16_t c = 0xFFFF;
    for(int i = 0; i < n; i++) for(int b = 7; b >= 0; b--) { int x = (c >> 15) ^ ((d[i] >> b) & 1); c <<= 1; if(x) c ^= 0x8005; }
    return c;
}
static void add(uint64_t at, uint32_t freq, int rssi, const uint8_t* payload, int n) {
    Msg* m = &msgs[msg_count++]; m->start = at; m->freq = freq; m->rssi = rssi; m->nbits = 0; m->bit_us = send_bit_us;
    uint8_t f[64]; int k = 0; for(int i = 0; i < 4; i++) f[k++] = 0xAA; f[k++] = 0xD3; f[k++] = 0x91;
    int h = k; f[k++] = n; memcpy(f + k, payload, n); k += n; uint16_t c = crc(f + h, k - h); f[k++] = c >> 8; f[k++] = c;
    for(int i = 0; i < k; i++) for(int b = 7; b >= 0; b--) m->bits[m->nbits++] = (f[i] >> b) & 1;
    printf("sent t=%.3f s %.3f MHz:", (at - 1000000) / 1e6, freq / 1e6); for(int i = h; i < k; i++) printf(" %02X", f[i]); printf("\n");
}
static Msg* active(uint64_t t) {
    for(int i = 0; i < msg_count; i++) if(t >= msgs[i].start && t < msgs[i].start + (uint64_t)(msgs[i].nbits * msgs[i].bit_us)) return &msgs[i];
    return NULL;
}
/* The radio's registers, and how they got their values */
static uint8_t regs[0x40]; static bool cal_stored, cal_broken, in_rx; static uint64_t rx_at; static const char* fault = "";
static bool control;
static int faulty(void) { return -97 + rand() % 11; } /* -97 to -87 dBm, now and then above -90 */
static int control_rssi(uint64_t t) {
    int quiet = -112 + rand() % 5; int64_t away = 1000000; for(int i = 0; i < CH_COUNT; i++) { int64_t d = llabs((int64_t)tuned - (int64_t)channels[i]); if(d < away) away = d; }
    if(away > 1000) return tuned % 3 ? quiet : faulty();
    if(tuned / 10000 != 86845 && tuned / 10000 != 86844) return quiet;
    if(!strcmp(fault, "early") && t - rx_at < 900) return faulty();
    if(!strcmp(fault, "cal") && cal_stored) return faulty();
    if(!strcmp(fault, "regs") && cal_broken) return -88;
    if(!strcmp(fault, "signal")) return faulty();
    return quiet;
}
static int air_rssi(uint64_t t) {
    if(control) return control_rssi(t);
    int noise = -98 + rand() % 5;
    if(carrier && t > 3000000) return -50;
    Msg* m = active(t); if(!m) return noise;
    int off = abs((int)m->freq - (int)tuned) / 1000;
    int r = m->rssi - (off < 10 ? 0 : off <= 100 ? 14 : 50); return r > noise ? r : noise;
}
static void emit(int level, uint32_t us) { if(us && async_on) capture(level, us, capture_ctx); }
static void generate(uint64_t to) {
    while(gen_us < to) {
        Msg* m = active(gen_us);
        if(m && abs((int)m->freq - (int)tuned) <= 100000) {
            double t = 0; int i = 0; 
            while(i < m->nbits) { int j = i; while(j < m->nbits && m->bits[j] == m->bits[i]) j++;
                double edge = j * BIT_US + (rnd() - 0.5) * 9; if(j == m->nbits) edge = j * BIT_US;
                emit(m->bits[i], (uint32_t)(edge - t)); level_now = !m->bits[i]; t = edge; i = j; }
            gen_us += (uint64_t)(m->nbits * BIT_US) + 1;
        } else { uint32_t n = 16 + (uint32_t)(-log(rnd()) * 45); emit(level_now, n); level_now = !level_now; gen_us += n; }
    }
}
typedef struct { uint32_t ms; InputKey key; InputType type; } Press;
static const Press script[] = {{10000, InputKeyOk, InputTypeShort}, {11000, InputKeyDown, InputTypeShort}, {11200, InputKeyDown, InputTypeShort},
    {15000, InputKeyOk, InputTypeShort}, {20000, InputKeyBack, InputTypeShort}, {35000, InputKeyOk, InputTypeLong}, {36000, InputKeyOk, InputTypeShort}, {40000, InputKeyBack, InputTypeShort}};
static size_t pressed;
static void advance(uint64_t us) { now_us += us;
    if(control && pressed < sizeof(script) / sizeof(script[0]) && now_us / 1000 - 1000 >= script[pressed].ms && *sim_app->mutex == 0) {
        InputEvent e = {script[pressed].key, script[pressed].type}; pressed++; furi_check(handle_input(sim_app, &e)); }
    if(async_on) generate(now_us);
    if(now_us >= end_us) sim_app->stop = true; }

const FuriHalSpiBusHandle furi_hal_spi_bus_handle_subghz = {0};
const NotificationSequence sequence_blink_green_10, sequence_display_backlight_enforce_on, sequence_display_backlight_enforce_auto;
uint32_t furi_get_tick(void) { return now_us / 1000; }
void furi_delay_tick(uint32_t n) { advance((now_us / 1000 + n) * 1000 - now_us); }
void furi_delay_ms(uint32_t n) { advance(n * 1000ull); }
void furi_delay_us(uint32_t n) { advance(n); }
int furi_mutex_acquire(FuriMutex* m, uint32_t t) { UNUSED(t); furi_check(*m == 0); *m = 1; return 0; }
int furi_mutex_release(FuriMutex* m) { furi_check(*m == 1); *m = 0; return 0; }
FuriMutex* furi_mutex_alloc(int t) { UNUSED(t); return calloc(1, sizeof(int)); }
FuriString* furi_string_alloc(void) { FuriString* s = calloc(1, sizeof(*s)); s->cap = 1 << 16; s->s = calloc(1, s->cap); return s; }
void furi_string_reset(FuriString* s) { s->n = 0; s->s[0] = 0; }
int furi_string_cat_printf(FuriString* s, const char* f, ...) { va_list a; va_start(a, f); s->n += vsnprintf(s->s + s->n, s->cap - s->n, f, a); va_end(a); furi_check(s->n < s->cap); return 0; }
int furi_string_printf(FuriString* s, const char* f, ...) { va_list a; va_start(a, f); s->n = vsnprintf(s->s, s->cap, f, a); va_end(a); return 0; }
const char* furi_string_get_cstr(const FuriString* s) { return s->s; }
size_t furi_string_size(const FuriString* s) { return s->n; }
bool storage_file_is_open(File* f) { return f->f != NULL; }
size_t storage_file_write(File* f, const void* d, size_t n) { advance(1500); return fwrite(d, 1, n, f->f); }
bool storage_file_sync(File* f) { advance(8000); return fflush(f->f) == 0; }
bool storage_file_close(File* f) { fclose(f->f); f->f = NULL; return true; }
bool storage_file_open(File* f, const char* p, int a, int b) { UNUSED(p); UNUSED(a); UNUSED(b); f->f = fopen("sim_capture.txt", "w"); return f->f != NULL; }
bool storage_simply_mkdir(Storage* s, const char* p) { UNUSED(s); UNUSED(p); return true; }
void furi_hal_rtc_get_datetime(DateTime* d) { *d = (DateTime){2026, 12, 28, 3, 10, 0}; }
FuriHalCortexTimer furi_hal_cortex_timer_get(uint32_t t) { return now_us + t; }
bool furi_hal_cortex_timer_is_expired(FuriHalCortexTimer t) { return (uint32_t)now_us >= t; }
static bool nonsense, in_block; /* in_block: a block read has not been ended yet */
static bool taken; /* taking the bus is slow on the real Flipper, about 0.1 ms */
void furi_hal_spi_acquire(const FuriHalSpiBusHandle* b) { UNUSED(b); furi_check(!taken); taken = true; advance(100); }
void furi_hal_spi_release(const FuriHalSpiBusHandle* b) { UNUSED(b); furi_check(taken); taken = false; in_block = false; }
static uint64_t stuck_until;
bool furi_hal_gpio_read(int p) { UNUSED(p); if(!strcmp(fault, "ready") && now_us > stuck_until + 40000) stuck_until = now_us + 2500; if(now_us < stuck_until) { advance(1); return true; } return false; }
/* Packet mode: the radio samples bits at its own speed into a 64 byte buffer */
static uint8_t fifo[65]; static int fifo_bits; static bool fifo_over; static double fifo_at;
static int stuck_kind; static uint64_t stuck_next = 4000000; static bool stuck_now;
static void fifo_fill(void) {
    if(stuck_kind && in_rx && now_us > stuck_next) { stuck_next = now_us + 3000000; stuck_now = true; if(stuck_kind == 2) in_rx = false; }
    if(stuck_now) { fifo_at = now_us; return; }
    if(!in_rx || regs[CC1101_PKTCTRL0] != 0x02 || fifo_over) return;
    double step = 1e6 / (26e6 * (256 + regs[CC1101_MDMCFG3]) * pow(2, (regs[CC1101_MDMCFG4] & 15) - 28));
    while(fifo_at < now_us) {
        Msg* m = active((uint64_t)fifo_at); int bit = rand() & 1; double next = fifo_at + step;
        if(m && abs((int)m->freq - (int)tuned) < 60000) { double at = (fifo_at - m->start) / m->bit_us;
            if(fabs(step / m->bit_us - 1) < 0.03) { int k = (int)at; bit = m->bits[k]; next = m->start + (k + 1.5) * m->bit_us; } /* the radio follows the sender's clock */
            else { at += (rnd() - 0.5) * 0.12; int k = at < 0 ? 0 : at >= m->nbits ? m->nbits - 1 : (int)at; bit = m->bits[k]; } }
        if(fifo_bits >= 512) { fifo_over = true; return; }
        if(fifo_bits % 8 == 0) fifo[fifo_bits / 8] = 0;
        fifo[fifo_bits / 8] |= bit << (7 - fifo_bits % 8); fifo_bits++; fifo_at = next;
    }
}
static void retune(void) { uint64_t w = (regs[CC1101_FREQ2] << 16) | (regs[CC1101_FREQ1] << 8) | regs[CC1101_FREQ0]; tuned = (w * 26000000ull + 32768) >> 16; }
static void calibrate(void) { regs[CC1101_FSCAL3] = 0xE9; regs[CC1101_FSCAL2] = 0x2A; regs[CC1101_FSCAL1] = (tuned / 100000) & 0x1F; cal_stored = cal_broken = false; }
bool furi_hal_spi_bus_tx(const FuriHalSpiBusHandle* b, const uint8_t* d, size_t n, uint32_t t) {
    UNUSED(b); UNUSED(t); furi_check(preset_loaded && taken && !in_block); advance(6 + n);
    if(n == 1) {
        furi_check(d[0] != CC1101_STROBE_STX && d[0] != CC1101_STROBE_SFSTXON);
        if(d[0] == CC1101_STROBE_SIDLE) in_rx = false;
        if(d[0] == CC1101_STROBE_SCAL) { furi_check(!in_rx); retune(); calibrate(); }
        if(d[0] == CC1101_STROBE_SFRX) { furi_check(!in_rx); fifo_bits = 0; fifo_over = false; }
        if(d[0] == CC1101_STROBE_SRX) { furi_check(!in_rx); stuck_now = false; retune(); in_rx = true; rx_at = now_us; fifo_at = now_us + 90; }
        return true;
    }
    furi_check(!in_rx); /* settings may only change while idle */
    uint8_t at = d[0] & 0x3F; furi_check(!(d[0] & CC1101_READ)); furi_check(n == 2);
    for(size_t i = 1; i < n; i++) regs[at + i - 1] = d[i];
    if(at == CC1101_FREQ2) retune();
    if(at == CC1101_FSCAL3) { cal_stored = true; cal_broken = false; if(!strcmp(fault, "regs") && tuned / 100000 == 8684 && rand() % 7 == 0) { regs[CC1101_FSCAL1] ^= 0x10; cal_broken = true; } }
    return true;
}
bool furi_hal_spi_bus_trx(const FuriHalSpiBusHandle* b, const uint8_t* tx, uint8_t* rx, size_t n, uint32_t t) {
    UNUSED(b); UNUSED(t); furi_check(taken && !in_block); advance(6 + n); uint8_t at = tx[0] & 0x3F; bool burst = tx[0] & CC1101_BURST;
    if(!(tx[0] & CC1101_READ)) { /* a write with a pause between the bytes arrives intact */
        furi_check(n == 2 && !burst && at < 0x30 && !in_rx); regs[at] = tx[1]; rx[0] = rx[1] = 0;
        if(at == CC1101_FREQ0) retune();
        if(at == CC1101_FSCAL1) { cal_stored = true; cal_broken = !strcmp(fault, "regs") && tuned / 100000 == 8684 && rand() % 7 == 0; if(cal_broken) regs[at] ^= 0x10; }
        return true;
    }
    rx[0] = !in_rx ? 0x00 : now_us - rx_at < 76 ? 0x50 : 0x10;
    fifo_fill();
    if(at == CC1101_FIFO) { int have = fifo_bits / 8, want = n - 1; furi_check(burst && want <= 64); in_block = true;
        if(nonsense && want > have) { memset(rx + 1, 0x55, want); fifo_bits = 0; return true; }
        furi_check(nonsense || (want <= have && (want < have || fifo_over)));
        memcpy(rx + 1, fifo, want); memmove(fifo, fifo + want, sizeof(fifo) - want); fifo_bits -= want * 8; return true; }
    if(at >= 0x30) { furi_check(burst && n == 2); /* status registers need the burst bit */
        if(at == (CC1101_STATUS_RSSI & 0x3F)) { furi_check((in_rx || stuck_now) && now_us - rx_at >= 500); int r = (air_rssi(now_us) + 74) * 2; rx[1] = (uint8_t)(r < 0 ? r + 256 : r); }
        else if(at == (CC1101_STATUS_RXBYTES & 0x3F)) { rx[1] = fifo_bits / 8 | (fifo_over ? 0x80 : 0); static int stay, odd; if(nonsense && !stay && rand() % 60 == 0) { stay = 2 + rand() % 6; odd = rand(); } if(stay) { stay--; rx[1] = odd; } }
        else if(at == (CC1101_STATUS_MARCSTATE & 0x3F)) rx[1] = in_rx ? 0x0D : 0x01; else furi_check(false);
    } else { furi_check(burst || n == 2); for(size_t i = 1; i < n; i++) rx[i] = regs[at + i - 1]; }
    if(!strcmp(fault, "spi") && rand() % 60 == 0) memset(rx, 0, n); /* the firmware reports success even then */
    return true;
}
void furi_hal_subghz_load_custom_preset(const uint8_t* p) { furi_check(!taken); int i = 0; while(p[i]) i += 2; for(int k = 0; k < 8; k++) furi_check(p[i + 2 + k] == 0); for(i = 0; p[i]; i += 2) regs[p[i]] = p[i + 1]; in_rx = false; preset_loaded = true; }
uint32_t furi_hal_subghz_set_frequency_and_path(uint32_t f) { furi_check(!taken); uint8_t w[3]; frequency_bytes(f, w); memcpy(&regs[CC1101_FREQ2], w, 3); retune(); calibrate(); return f; }
void furi_hal_subghz_idle(void) { furi_check(!taken); in_rx = false; } void furi_hal_subghz_sleep(void) { furi_check(!async_on); }
float furi_hal_subghz_get_rssi(void) { furi_check(!taken); advance(20); return air_rssi(now_us); }
void furi_hal_subghz_start_async_rx(FuriHalSubGhzCaptureCallback c, void* x) { furi_check(!async_on); capture = c; capture_ctx = x; async_on = true; gen_us = rx_at = now_us; in_rx = true; }
void furi_hal_subghz_stop_async_rx(void) { furi_check(async_on); async_on = false; in_rx = false; }
void notification_message(NotificationApp* n, const NotificationSequence* s) { UNUSED(n); UNUSED(s); }
void furi_hal_power_suppress_charge_enter(void) {} void furi_hal_power_suppress_charge_exit(void) {}
void canvas_clear(Canvas* c) { UNUSED(c); } void canvas_set_font(Canvas* c, int f) { UNUSED(c); UNUSED(f); }
static bool show;
void canvas_draw_str(Canvas* c, int x, int y, const char* s) { UNUSED(c); UNUSED(x); furi_check(y <= 64); if(show) printf("  |%s\n", s); }
void canvas_draw_str_aligned(Canvas* c, int x, int y, int h, int v, const char* s) { UNUSED(c); UNUSED(h); UNUSED(v); furi_check(y <= 64); if(show) printf("  |%*s\n", x / 5, s); }
/* not used by the simulation */
#define STUB(sig) sig { furi_check(false); }
void furi_mutex_free(FuriMutex* m) { free(m); } void furi_string_free(FuriString* s) { free(s->s); free(s); }
STUB(File* storage_file_alloc(Storage* s)) STUB(void storage_file_free(File* f)) STUB(int furi_message_queue_put(FuriMessageQueue* q, const void* d, uint32_t t))
STUB(int furi_message_queue_get(FuriMessageQueue* q, void* d, uint32_t t)) STUB(FuriMessageQueue* furi_message_queue_alloc(int a, int b)) STUB(void furi_message_queue_free(FuriMessageQueue* q))
STUB(void* furi_record_open(const char* n)) STUB(void furi_record_close(const char* n)) STUB(ViewPort* view_port_alloc(void))
STUB(void view_port_draw_callback_set(ViewPort* v, void (*f)(Canvas*, void*), void* c)) STUB(void view_port_input_callback_set(ViewPort* v, void (*f)(InputEvent*, void*), void* c))
STUB(void gui_add_view_port(Gui* g, ViewPort* v, int l)) STUB(void view_port_update(ViewPort* v)) STUB(void view_port_enabled_set(ViewPort* v, bool e)) STUB(void gui_remove_view_port(Gui* g, ViewPort* v)) STUB(void view_port_free(ViewPort* v))
STUB(FuriThread* furi_thread_alloc_ex(const char* n, uint32_t s, int32_t (*f)(void*), void* c)) STUB(void furi_thread_set_priority(FuriThread* t, int p)) STUB(void furi_thread_start(FuriThread* t)) STUB(void furi_thread_join(FuriThread* t)) STUB(void furi_thread_free(FuriThread* t))

int main(int argc, char** argv) {
    const char* mode = argc > 1 ? argv[1] : "scan"; srand(argc > 2 ? atoi(argv[2]) : 1);
    App* app = calloc(1, sizeof(App)); sim_app = app; File file = {0}; int bus = 0;
    app->ring = malloc(RING_SIZE * 2); app->mutex = furi_mutex_alloc(0); app->line = furi_string_alloc(); app->file = &file; app->storage = &bus; app->notifications = &bus;
    app->threshold = -80; app->start_tick = 1000; for(int i = 0; i < CH_COUNT; i++) app->peak[i] = RSSI_FLOOR;
    end_us = 1000000 + 24000000ull; carrier = !strcmp(mode, "carrier");
    control = !strcmp(mode, "control"); if(control) { fault = argc > 3 ? argv[3] : "none"; app->cursor = 4; end_us = 1000000 + 45000000ull; }
    bool packets = !strcmp(mode, "packets");
    if(packets) { nonsense = argc > 4 && !strcmp(argv[4], "nonsense"); stuck_kind = argc < 5 ? 0 : !strcmp(argv[4], "jam") ? 1 : !strcmp(argv[4], "idle") ? 2 : 0; app->mode = ModePackets; app->wide = true; app->cursor = 9; send_bit_us = 1e6 / (argc > 3 ? atoi(argv[3]) : 76800); }

    if(packets) for(int i = 0; i < 12; i++) { uint8_t room[] = {1, 1, 0x20, (uint8_t)(200 + 5 * i), 0, 0xE0, 1}; add(1000000 + 1900000ull * (i + 1) + rand() % 9000, 868950000, -45, room, 7); }
    if(!carrier && !control && !packets) for(int i = 0; i < 10; i++) { /* room unit, then a weaker answer 60 ms later */
        uint8_t room[] = {1, 1, 0x20, (uint8_t)(200 + 5 * i), 0, 0xE0, 1}, valve[] = {1, 1, 0x06, (uint8_t)i};
        uint64_t at = 1000000 + 2000000ull * (i + 1) + rand() % 9000; add(at, 868050000, -45, room, 7); add(at + 60000, 868050000, -65, valve, 4); }
    if(!packets) app->mode = control || !strcmp(mode, "scan") ? ModeScan : ModeListen;
    if(!strcmp(mode, "wrong")) app->cursor = 5;
    if(!strcmp(mode, "keys")) { /* press random buttons and draw, checking for bad states */
        for(int i = 0; i < 20000; i++) { InputEvent e = {rand() % 6, rand() % 5}; handle_input(app, &e); furi_check(app->cursor < (app->wide ? CH_COUNT : CH_SHORT)); furi_check(app->threshold <= -30 && app->threshold >= -100); draw_callback(NULL, app); }
        printf("keys ok\n"); return 0; }
    if(!strcmp(mode, "replay")) { /* decode the PACKETs of a real recording: ./simulate replay 0 <file> */
        FILE* in = fopen(argv[3], "r"); static char line[8192]; uint32_t n = 0; uint8_t* ring = (uint8_t*)app->ring;
        while(fgets(line, sizeof(line), in)) {
            if(!strncmp(line, "PACKET", 6)) n = 0;
            if(!strncmp(line, "HEX: ", 5)) for(char* p = line + 5; p[0] > ' ' && p[1] > ' '; p += 2) { unsigned v; sscanf(p, "%2x", &v); ring[n++] = v; }
            if(!strncmp(line, "END", 3) && n) packets_decode(app, ring, 0, n, app->start_tick); }
        printf("screen: %s, messages %u\n", app->message, app->messages); return 0; }
    worker(app);
    show = true; draw_callback(NULL, app); show = false;
    printf("events=%u saved=%u hits:", app->events, app->saved); for(int i = 0; i < CH_SHORT; i++) printf(" %u", app->hits[i]); printf("\n");
    return 0;
}
