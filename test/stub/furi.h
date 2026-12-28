/* Minimal stand-ins for the Flipper functions the app uses, for test/simulate.c */
#pragma once
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define UNUSED(x) (void)(x)
#define COUNT_OF(x) (sizeof(x) / sizeof(x[0]))
#define furi_check(x) do { if(!(x)) { printf("CHECK FAILED: %s\n", #x); exit(3); } } while(0)
#define FURI_LOG_I(tag, ...) do { printf("  log: "); printf(__VA_ARGS__); printf("\n"); } while(0)
#define FURI_LOG_E FURI_LOG_I
#define EXT_PATH(x) x
#define FuriWaitForever 0xFFFFFFFFu
typedef int FuriMutex; typedef int FuriMessageQueue; typedef int NotificationApp; typedef int Storage;
typedef int Gui; typedef int ViewPort; typedef int Canvas; typedef int FuriThread; typedef int NotificationSequence;
typedef struct { FILE* f; } File;
typedef struct { char* s; size_t n, cap; } FuriString;
typedef struct { uint16_t year; uint8_t month, day, hour, minute, second; } DateTime;
typedef enum { InputKeyUp, InputKeyDown, InputKeyRight, InputKeyLeft, InputKeyOk, InputKeyBack } InputKey;
typedef enum { InputTypePress, InputTypeRelease, InputTypeShort, InputTypeLong, InputTypeRepeat } InputType;
typedef struct { InputKey key; InputType type; } InputEvent;
typedef uint32_t FuriHalCortexTimer;
typedef struct { int miso; } FuriHalSpiBusHandle;
typedef void (*FuriHalSubGhzCaptureCallback)(bool level, uint32_t duration, void* context);
enum { FuriMutexTypeNormal, FuriThreadPriorityHigh, FuriStatusOk, GuiLayerFullscreen, FSAM_WRITE, FSOM_CREATE_ALWAYS, FSAM_READ, FSOM_OPEN_EXISTING };
enum { FontSecondary, FontPrimary, FontBigNumbers, AlignRight, AlignBottom, AlignCenter, ColorWhite, ColorBlack };
typedef struct Canvas_ Canvas_;
#define RECORD_STORAGE "storage"
#define RECORD_NOTIFICATION "notification"
#define RECORD_GUI "gui"
extern const FuriHalSpiBusHandle furi_hal_spi_bus_handle_subghz;
extern const NotificationSequence sequence_blink_green_10, sequence_display_backlight_enforce_on, sequence_display_backlight_enforce_auto, sequence_display_backlight_on, sequence_display_backlight_off;
uint32_t furi_get_tick(void); void furi_delay_tick(uint32_t); void furi_delay_ms(uint32_t); void furi_delay_us(uint32_t);
int furi_mutex_acquire(FuriMutex*, uint32_t); int furi_mutex_release(FuriMutex*); FuriMutex* furi_mutex_alloc(int); void furi_mutex_free(FuriMutex*);
FuriString* furi_string_alloc(void); void furi_string_free(FuriString*); void furi_string_reset(FuriString*);
int furi_string_printf(FuriString*, const char*, ...); int furi_string_cat_printf(FuriString*, const char*, ...);
const char* furi_string_get_cstr(const FuriString*); size_t furi_string_size(const FuriString*);
bool storage_file_is_open(File*); size_t storage_file_write(File*, const void*, size_t); size_t storage_file_read(File*, void*, size_t); bool storage_file_sync(File*); bool storage_file_close(File*);
bool storage_file_open(File*, const char*, int, int); bool storage_simply_mkdir(Storage*, const char*); File* storage_file_alloc(Storage*); void storage_file_free(File*);
void furi_hal_rtc_get_datetime(DateTime*);
FuriHalCortexTimer furi_hal_cortex_timer_get(uint32_t); bool furi_hal_cortex_timer_is_expired(FuriHalCortexTimer);
void furi_hal_spi_acquire(const FuriHalSpiBusHandle*); void furi_hal_spi_release(const FuriHalSpiBusHandle*); bool furi_hal_gpio_read(int);
bool furi_hal_spi_bus_tx(const FuriHalSpiBusHandle*, const uint8_t*, size_t, uint32_t); bool furi_hal_spi_bus_trx(const FuriHalSpiBusHandle*, const uint8_t*, uint8_t*, size_t, uint32_t);
void furi_hal_subghz_load_custom_preset(const uint8_t*); uint32_t furi_hal_subghz_set_frequency_and_path(uint32_t); void furi_hal_subghz_idle(void); void furi_hal_subghz_sleep(void);
float furi_hal_subghz_get_rssi(void); void furi_hal_subghz_start_async_rx(FuriHalSubGhzCaptureCallback, void*); void furi_hal_subghz_stop_async_rx(void);
void notification_message(NotificationApp*, const NotificationSequence*); void furi_hal_power_suppress_charge_enter(void); void furi_hal_power_suppress_charge_exit(void);
void canvas_clear(Canvas*); void canvas_set_font(Canvas*, int); void canvas_draw_str(Canvas*, int, int, const char*); void canvas_draw_str_aligned(Canvas*, int, int, int, int, const char*);
int furi_message_queue_put(FuriMessageQueue*, const void*, uint32_t); int furi_message_queue_get(FuriMessageQueue*, void*, uint32_t); FuriMessageQueue* furi_message_queue_alloc(int, int); void furi_message_queue_free(FuriMessageQueue*);
void* furi_record_open(const char*); void furi_record_close(const char*);
ViewPort* view_port_alloc(void); void view_port_draw_callback_set(ViewPort*, void (*)(Canvas*, void*), void*); void view_port_input_callback_set(ViewPort*, void (*)(InputEvent*, void*), void*);
void gui_add_view_port(Gui*, ViewPort*, int); void view_port_update(ViewPort*); void view_port_enabled_set(ViewPort*, bool); void gui_remove_view_port(Gui*, ViewPort*); void view_port_free(ViewPort*);
FuriThread* furi_thread_alloc_ex(const char*, uint32_t, int32_t (*)(void*), void*); void furi_thread_set_priority(FuriThread*, int); void furi_thread_start(FuriThread*); void furi_thread_join(FuriThread*); void furi_thread_free(FuriThread*);
void canvas_draw_line(Canvas*, int, int, int, int);
#define EXTRA_BEACON_MAX_DATA_SIZE 31
enum { GapAdvChannelMapAll = 7, GapAdvPowerLevel_6dBm = 0x1F, GapAddressTypeRandom = 1 };
typedef struct { uint16_t min_adv_interval_ms, max_adv_interval_ms; int adv_channel_map, adv_power_level, address_type; uint8_t address[6]; } GapExtraBeaconConfig;
bool furi_hal_bt_extra_beacon_set_config(const GapExtraBeaconConfig*); bool furi_hal_bt_extra_beacon_set_data(const uint8_t*, uint8_t); bool furi_hal_bt_extra_beacon_start(void); bool furi_hal_bt_extra_beacon_stop(void); bool furi_hal_bt_extra_beacon_is_active(void);
const uint8_t* furi_hal_version_get_ble_mac(void); uint8_t furi_hal_power_get_pct(void);
void canvas_draw_rbox(Canvas*, int, int, int, int, int); void canvas_draw_rframe(Canvas*, int, int, int, int, int); void canvas_draw_circle(Canvas*, int, int, int); void canvas_set_color(Canvas*, int);
bool furi_hal_subghz_is_tx_allowed(uint32_t);
