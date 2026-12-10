#include <furi.h>
#include <gui/gui.h>
#include <input/input.h>
#include <storage/storage.h>
#include "nrf24_hal.h"
#include "board_profiles.h"
#include "acton_protocol.h"
#include "promiscuous_scan.h"



/*
 * RogueBoard
 *
 * Adds REAL Acton pairing and basic drive control. Exway is still scan-only (no drive protocol known yet).
 *
 * SAFETY DESIGN (read before testing):
 *   - ARM is explicit: long-press OK to toggle armed/disarmed. Until
 *     armed, Up/Down do nothing and the board is held at neutral.
 *   - Throttle is RAMPED, never snapped: holding Up/Down moves a
 *     *target*, and the actual sent value steps toward it a little
 *     each tick (THROTTLE_STEP_PER_TICK). Letting go ramps back to
 *     neutral the same way, it doesn't cut instantly.
 *   - Releasing both buttons, disarming, or losing the connection
 *     (MAX_RTR from acton_send_drive_frame) all force the target
 *     back to neutral immediately.
 *   - Exiting (Back) always sends one final neutral frame before
 *     leaving drive mode, whether armed or not
 */

#define ACTON_BOARD_MIN     32   // max acceleration
#define ACTON_BOARD_CENTER  128  // neutral
#define ACTON_BOARD_MAX     230  // max brake
#define THROTTLE_STEP_PER_TICK 6 // ramp rate - higher = more aggressive
#define DRIVE_TICK_MS       40

typedef enum {
    ScreenMainMenu,
    ScreenMenu,     // the scan / found-devices list (reached via "Sniff & Connect")
    ScreenScanning, // static user artwork shown while run_full_scan() runs
    ScreenPairing,
    ScreenDrive,
    ScreenConfig,
    ScreenAbout,
} Screen;

#define APP_VERSION "v0.9"

#define MAIN_MENU_ITEM_COUNT 3
static const char* main_menu_items[MAIN_MENU_ITEM_COUNT] = {
    "Sniff & Connect",
    "Config",
    "About",
};

/*
 * Button-role config for Drive mode.
 *
 * At the moment, only Acton is reliably drivable, and its real protocol is a single
 * accelerate/brake axis (boardMin=accel, boardCenter=neutral,
 * boardMax=brake) -- NOT true forward/reverse. Exway's protocol does
 * have real reverse gears, but Exway isn't drivable yet. So this
 * config is deliberately framed as "which button accelerates, which
 * brakes" rather than forward/reverse, to match what the hardware
 * actually does right now. If a future drivable board supports real
 * reverse, a third role can be added here then.
 *
 * NOTE: this is IN-MEMORY ONLY. WILL RESET UPON RESTART
 */
typedef struct {
    InputKey accelerate_button;
    InputKey brake_button;
} ButtonConfig;

static const char* button_name(InputKey key) {
    switch(key) {
        case InputKeyUp: return "Up";
        case InputKeyDown: return "Down";
        case InputKeyLeft: return "Left";
        case InputKeyRight: return "Right";
        default: return "?";
    }
}

// Cycles to the next of the 4 directional buttons, skipping whichever
// one is currently assigned to `avoid` so the two roles can never
// collide on the same physical button.
static InputKey next_button_skipping(InputKey current, InputKey avoid) {
    static const InputKey order[4] = {InputKeyUp, InputKeyDown, InputKeyLeft, InputKeyRight};
    uint8_t idx = 0;
    for(uint8_t i = 0; i < 4; i++) if(order[i] == current) { idx = i; break; }
    InputKey next = order[(idx + 1) % 4];
    if(next == avoid) next = order[(idx + 2) % 4];
    return next;
}

/*
 * Persistent config storage, so button mapping survives an app
 * restart. Saved to the SD card's per-app data folder (standard
 * Flipper convention - APP_DATA_PATH resolves to
 * /ext/apps_data/rogueboard_sniffer/config.bin), NOT bundled into
 * the .fap itself, so it's writable at runtime.
 *
 * CONFIG_MAGIC guards against loading a leftover file from a much
 * earlier version of this struct (or a corrupted file) as if it were
 * valid - if the magic byte doesn't match, we silently fall back to
 * defaults rather than loading garbage into InputKey fields.
 */
#define CONFIG_MAGIC 0xB5

typedef struct {
    uint8_t magic;
    InputKey accelerate_button;
    InputKey brake_button;
} SavedConfig;

static void config_save(const ButtonConfig* config) {
    Storage* storage = furi_record_open(RECORD_STORAGE);
    storage_common_mkdir(storage, APP_DATA_PATH("")); // harmless if it already exists

    File* file = storage_file_alloc(storage);
    SavedConfig saved = {
        .magic = CONFIG_MAGIC,
        .accelerate_button = config->accelerate_button,
        .brake_button = config->brake_button,
    };

    if(storage_file_open(file, APP_DATA_PATH("config.bin"), FSAM_WRITE, FSOM_CREATE_ALWAYS)) {
        storage_file_write(file, &saved, sizeof(saved));
        storage_file_close(file);
    }
    // Save failures are not fatal here - worst case, the next change
    // or restart just doesn't persist. Not worth aborting the app over.

    storage_file_free(file);
    furi_record_close(RECORD_STORAGE);
}

// Returns true and fills *config if a valid saved file was found;
// leaves *config untouched (caller should already have defaults set)
// and returns false otherwise.
static bool config_load(ButtonConfig* config) {
    Storage* storage = furi_record_open(RECORD_STORAGE);
    File* file = storage_file_alloc(storage);
    bool ok = false;

    if(storage_file_open(file, APP_DATA_PATH("config.bin"), FSAM_READ, FSOM_OPEN_EXISTING)) {
        SavedConfig saved;
        if(storage_file_read(file, &saved, sizeof(saved)) == sizeof(saved) &&
           saved.magic == CONFIG_MAGIC) {
            config->accelerate_button = saved.accelerate_button;
            config->brake_button = saved.brake_button;
            ok = true;
        }
        storage_file_close(file);
    }

    storage_file_free(file);
    furi_record_close(RECORD_STORAGE);
    return ok;
}

#define MAX_FOUND_DEVICES       10

/*
 * Found-devices list model (replaces the static per-brand menu).
 *
 * A row is either:
 *   - a KNOWN match: some profile's presence check (RSSI sweep for
 *     promiscuous brands, or a lightweight ACK probe for fixed-pairing
 *     brands) found something, so label it by brand.
 *   - an UNKNOWN hit: the generic full-spectrum RSSI sweep found energy
 *     on a channel that no known profile's range/signature explains.
 */
typedef struct {
    char label[16];
    uint8_t rssi_bars;
    int profile_index; // -1 if unidentified (no profile match)
    bool drivable; // true ONLY for a board found via the active pairing-mode
                    // probe. A passively-detected board (already paired,
                    // driving normally) is presence-only by design -- see
                    // board_profiles.h's privacy note. Never set this true
                    // for a passive-detection result, even though the
                    // address is technically known for a moment during
                    // validation; that address is discarded, never stored
                    // here or anywhere else.
} FoundDevice;

static FoundDevice found_devices[MAX_FOUND_DEVICES];
static uint8_t found_device_count;
static int8_t selected_device = -1;

// --- Acton channel table: CONFIRMED from Hardware.cpp ---
// Real values: an interleaved spread across the full 2.4GHz
// band (2402-2480MHz), not a simple linear sequence. In MHz:
// 2402, 2425, 2448, 2471, 2405, 2428, 2451, 2474,
// 2408, 2431, 2454, 2477, 2411, 2434, 2457, 2480
// Moved up here (was previously further down the file) because
// quick_probe_fixed_pairing() below needs it too.
static const uint8_t acton_channel_table[16] = {
    0x02, 0x19, 0x30, 0x47, 0x05, 0x1C, 0x33, 0x4A,
    0x08, 0x1F, 0x36, 0x4D, 0x0B, 0x22, 0x39, 0x50
};

// Lightweight presence probe for fixed-pairing brands (Acton): a
// real stage-1-only check -- transmit the binding command on the
// universal pairing address across each channel, and see if anything
// ACKs. Deliberately stops there rather than completing the rest of
// the handshake in acton_protocol.c's acton_pair() (negotiation +
// address exchange), since a menu-level "is one here?" scan shouldn't
// silently also bind to it.
//
// This only detects a board that's currently IN PAIRING MODE (e.g. a
// button held on the board) -- it canNOT see an already-paired board
// quietly driving, since that board is listening on its own private
// address, not the universal one. A "not found" here does not mean
// "no Acton board nearby", just "none in pairing mode right now".
static bool quick_probe_fixed_pairing(const BoardProfile* profile, uint8_t* out_bars) {
    nrf24_write_register(NRF24_REG_CONFIG, 0x0E);    // CRC on, 2-byte, power up, PTX
    nrf24_write_register(NRF24_REG_RF_SETUP, 0x0B);  // low power, 2Mbps
    nrf24_write_register(NRF24_REG_SETUP_AW, 0x03);  // 5-byte addresses

    for(uint8_t ch = 0; ch < 16; ch++) {
        nrf24_write_register(NRF24_REG_RF_CH, acton_channel_table[ch]);
        nrf24_write_register_bytes(NRF24_REG_TX_ADDR, profile->pairing_address, 5);
        nrf24_write_register_bytes(NRF24_REG_RX_ADDR_P0, profile->pairing_address, 5);
        nrf24_write_register(NRF24_REG_STATUS, 0x70); // clear IRQs
        nrf24_exec_command(NRF24_CMD_FLUSH_TX);

        uint8_t binding_msg[2] = {profile->pairing_cmd_byte, 0x00};
        nrf24_write_tx_payload(binding_msg, 2);
        nrf24_pulse_ce();

        for(uint8_t attempt = 0; attempt < 11; attempt++) {
            furi_delay_ms(2);
            uint8_t status1 = nrf24_exec_command(NRF24_CMD_NOP);
            uint8_t status2 = nrf24_exec_command(NRF24_CMD_NOP);
            if(status1 != status2) continue;

            if(status1 & 0x20) { // TX_DS - ACK received, something's listening
                *out_bars = 3;
                return true;
            }
            if(status1 & 0x10) { // MAX_RTR - try again on this channel
                nrf24_write_register(NRF24_REG_STATUS, 0x70);
                nrf24_exec_command(NRF24_CMD_FLUSH_TX);
                nrf24_write_tx_payload(binding_msg, 2);
                nrf24_pulse_ce();
            }
        }
    }
    return false;
}

// Generic full-spectrum sweep for anything that doesn't match a known
// profile. Scans the whole legal 2400-2483MHz range and reports up to
// two distinct unexplained hot spots as "UNIDENTIFIED" rows.
// This cannot tell whether two unidentified hits are the
// same device seen twice or two different devices -- it only has
// channel-level RSSI to go on, no address/identity info.
static void scan_unidentified(FoundDevice* out, uint8_t* out_count, uint8_t max_count) {
    *out_count = 0;
    uint8_t hit_counts[84] = {0};

    for(uint8_t ch = 0; ch < 84; ch += 2) {
        nrf24_write_register(NRF24_REG_RF_CH, ch);
        nrf24_ce_high();
        uint8_t hits = 0;
        for(uint8_t s = 0; s < 8; s++) { // lighter sampling than per-brand sweep - this covers 2x the channels
            if(nrf24_read_rpd()) hits++;
            furi_delay_ms(1);
        }
        nrf24_ce_low();
        hit_counts[ch] = hits;
    }

    for(uint8_t pass = 0; pass < max_count; pass++) {
        uint8_t best_ch = 0, best_hits = 0;
        for(uint8_t ch = 0; ch < 84; ch++) {
            if(hit_counts[ch] > best_hits) { best_hits = hit_counts[ch]; best_ch = ch; }
        }
        if(best_hits < 3) break; // nothing else worth reporting

        FoundDevice* d = &out[*out_count];
        snprintf(d->label, sizeof(d->label), "UNIDENTIFIED");
        d->rssi_bars = (best_hits >= 6) ? 3 : (best_hits >= 4) ? 2 : 1;
        d->profile_index = -1;
        (*out_count)++;

        // Mask out this channel and its neighbors so the next pass finds
        // a genuinely different hotspot rather than the same one again.
        for(int8_t m = (int8_t)best_ch - 6; m <= (int8_t)best_ch + 6; m++) {
            if(m >= 0 && m < 84) hit_counts[m] = 0;
        }
    }
}

static void run_full_scan(void) {
    found_device_count = 0;
    selected_device = -1;

    for(int i = 0; i < PROFILE_COUNT && found_device_count < MAX_FOUND_DEVICES; i++) {
        const BoardProfile* profile = &board_profiles[i];
        if(profile->detection == DetectionNone) continue;


        // A brand can support BOTH paths at once (Acton does) -- these
        // represent two genuinely different real-world situations (an
        // already-paired board driving normally, vs. a different board
        // currently sitting in pairing mode), so both get checked and
        // both can independently produce their own row.

        if((profile->detection & DetectionPromiscuous) && found_device_count < MAX_FOUND_DEVICES) {
            // Real validation only: the payload must actually decode per
            // the profile's own validation strategy. No decode = no row
            // for this brand, ever - an unexplained hit falls through to
            // the generic unidentified sweep instead of being mislabeled.
            //
            // PRIVACY: result.address is deliberately never read or
            // copied here. A board found this way is presence-only -
            // see board_profiles.h's note on why this isn't a limitation
            // we're planning to lift.
            PromiscuousScanResult result;
            if(promiscuous_scan_and_validate(profile, &result)) {
                FoundDevice* d = &found_devices[found_device_count];
                snprintf(d->label, sizeof(d->label), "%s", profile->brand_name);
                d->rssi_bars = 3; // a validated decode is as strong a signal as it gets
                d->profile_index = i;
                d->drivable = false; // passive detection - presence only, see struct comment
                found_device_count++;
            }
        }

        if((profile->detection & DetectionFixedPairing) && found_device_count < MAX_FOUND_DEVICES) {
            uint8_t bars = 0;
            if(quick_probe_fixed_pairing(profile, &bars)) {
                FoundDevice* d = &found_devices[found_device_count];
                snprintf(d->label, sizeof(d->label), "%s", profile->brand_name);
                d->rssi_bars = bars;
                d->profile_index = i;
                d->drivable = true; // this path IS a real pairing-mode board, can be paired+driven
                found_device_count++;
            }
        }
    }

    if(found_device_count < MAX_FOUND_DEVICES) {
        uint8_t unident_count = 0;
        scan_unidentified(&found_devices[found_device_count], &unident_count,
                           MAX_FOUND_DEVICES - found_device_count);
        found_device_count += unident_count;
    }

    // Highlight the first result immediately when the list is displayed.
    selected_device = (found_device_count > 0) ? 0 : -1;
}

typedef struct {
    FuriMutex* mutex;
    bool running;
    Screen screen;
    Screen return_to_screen; // where Back in Config/About goes (always ScreenMainMenu today,
                              // but kept as a field rather than hardcoded in case a later
                              // screen wants to open Config directly)

    // Main menu state
    uint8_t main_menu_selection;

    // Config screen state
    ButtonConfig button_config;
    uint8_t config_selected_row; // 0 = accelerate, 1 = brake

    // Pairing screen state
    bool pairing_in_progress;
    ActonPairResult pair_result;
    ActonPairOutcome pair_outcome;

    // Drive screen state
    bool armed;
    bool accel_held, brake_held;
    float current_throttle;
    float target_throttle;
    bool link_ok;
    uint8_t board_battery;
} AppState;

static void draw_rssi_bars(Canvas* canvas, int x, int y, uint8_t bars, bool selected) {
    canvas_set_color(canvas, selected ? ColorWhite : ColorBlack);
    for(uint8_t b = 0; b < 3; b++) {
        int h = (b + 1) * 3;
        if(b < bars) canvas_draw_box(canvas, x + b * 5, y - h, 3, h);
        else canvas_draw_frame(canvas, x + b * 5, y - h, 3, h);
    }
    canvas_set_color(canvas, ColorBlack);
}

static void draw_callback(Canvas* canvas, void* ctx) {
    AppState* state = ctx;
    furi_mutex_acquire(state->mutex, FuriWaitForever);
    canvas_clear(canvas);
    canvas_set_font(canvas, FontPrimary);

    if(state->screen == ScreenMainMenu) {
        canvas_draw_str(canvas, 2, 10, "RogueBoard");
        canvas_set_font(canvas, FontSecondary);

        int y = 27;
        for(uint8_t i = 0; i < MAIN_MENU_ITEM_COUNT; i++) {
            bool selected = (state->main_menu_selection == i);
            if(selected) {
                canvas_draw_box(canvas, 1, y - 10, 126, 12);
                canvas_set_color(canvas, ColorWhite);
            }
            canvas_draw_str(canvas, 7, y, main_menu_items[i]);
            if(selected) canvas_set_color(canvas, ColorBlack);
            y += 13;
        }
        canvas_draw_str(canvas, 2, 63, "");

    } else if(state->screen == ScreenConfig) {
        canvas_draw_str(canvas, 2, 10, "Config");
        canvas_set_font(canvas, FontSecondary);
        canvas_draw_str(canvas, 2, 22, "Drive button mapping:");

        char line[32];
        for(uint8_t row = 0; row < 2; row++) {
            bool selected = (state->config_selected_row == row);
            int y = (row == 0) ? 36 : 48;
            if(selected) {
                canvas_draw_box(canvas, 1, y - 9, 126, 11);
                canvas_set_color(canvas, ColorWhite);
            }
            if(row == 0)
                snprintf(line, sizeof(line), "Accelerate: %s", button_name(state->button_config.accelerate_button));
            else
                snprintf(line, sizeof(line), "Brake: %s", button_name(state->button_config.brake_button));
            canvas_draw_str(canvas, 5, y, line);
            if(selected) canvas_set_color(canvas, ColorBlack);
        }

        canvas_draw_str(canvas, 2, 63, "U/D:row L/R:change Bk:back");

    } else if(state->screen == ScreenAbout) {
        canvas_draw_str(canvas, 2, 10, "About");
        canvas_set_font(canvas, FontSecondary);
        canvas_draw_str(canvas, 2, 22, "RogueBoard" APP_VERSION);
        canvas_draw_str(canvas, 2, 33, "nRF24 e-skate scanner");
        canvas_draw_str(canvas, 2, 44, "Drivable: Acton. Scan-");
        canvas_draw_str(canvas, 2, 54, "only: Exway. See NOTICE.md");
        canvas_draw_str(canvas, 2, 63, "https://github.com/Zephyr-crypto411/Rogueboard");

    } else if(state->screen == ScreenMenu) {
        canvas_draw_str(canvas, 2, 10, "NRF Sniff");
        canvas_set_font(canvas, FontSecondary);

        if(found_device_count == 0) {
            canvas_draw_str(canvas, 2, 26, "No devices found.");
            canvas_draw_str(canvas, 2, 38, "OK: scan");
        } else {
            // Three rows fit between the title and footer. Keep the selected
            // device centered when possible, like ProtoPirate's scrolling list.
            uint8_t first = 0;
            if(selected_device > 0) first = (uint8_t)selected_device - 1;
            if(found_device_count > 3 && first > found_device_count - 3)
                first = found_device_count - 3;

            for(uint8_t row = 0; row < 3 && (first + row) < found_device_count; row++) {
                uint8_t i = first + row;
                FoundDevice* d = &found_devices[i];
                bool is_selected = (selected_device == (int8_t)i);
                int y = 28 + (row * 12);
                if(is_selected) {
                    canvas_draw_box(canvas, 1, y - 9, 126, 11);
                    canvas_set_color(canvas, ColorWhite);
                }
                char label_with_marker[18];
                snprintf(label_with_marker, sizeof(label_with_marker), "%s%s",
                         d->label, d->drivable ? "*" : "");
                canvas_draw_str(canvas, 5, y, label_with_marker);
                draw_rssi_bars(canvas, 112, y, d->rssi_bars, is_selected);
                if(is_selected) canvas_set_color(canvas, ColorBlack);
            }
        }
        canvas_draw_str(canvas, 2, 63, "OK:scan U/D:select Rt:pair");

    } else if(state->screen == ScreenScanning) {
        // Static full-screen artwork: no title, footer, animation, or margins.
        canvas_clear(canvas);
canvas_set_font(canvas, FontPrimary);
canvas_draw_str_aligned(
    canvas,
    64,
    32,
    AlignCenter,
    AlignCenter,
    "scanning..."
);

    } else if(state->screen == ScreenPairing) {
        if(state->pairing_in_progress) {
            // Static, not animated: acton_pair() is one opaque blocking
            // call with no checkpoints exposed to app.c (unlike
            // run_full_scan() above, which naturally checks one brand
            // at a time). Animating this too would mean adding tick
            // callbacks into acton_protocol.c's internals - skipped for
            // now, flagged here if it's worth doing later.
            canvas_set_font(canvas, FontSecondary);
            canvas_draw_str(canvas, 2, 28, "Put board in pairing mode");
            canvas_draw_str(canvas, 2, 40, "now. Searching...");
        } else {
            canvas_draw_str(canvas, 2, 10, "Acton Pairing");
            canvas_set_font(canvas, FontSecondary);
            switch(state->pair_result) {
                case ActonPairSuccess:
                    canvas_draw_str(canvas, 2, 28, "Paired! Entering drive...");
                    break;
                case ActonPairFailed_NoBoardFound:
                    canvas_draw_str(canvas, 2, 28, "No board found.");
                    break;
                case ActonPairFailed_NegotiationLost:
                    canvas_draw_str(canvas, 2, 28, "Lost signal mid-pair.");
                    canvas_draw_str(canvas, 2, 40, "Try moving closer.");
                    break;
                case ActonPairFailed_Timeout:
                    canvas_draw_str(canvas, 2, 28, "Board never replied.");
                    break;
                default: break;
            }
            canvas_draw_str(canvas, 2, 56, "Back: menu");
        }

    } else if(state->screen == ScreenDrive) {
        canvas_draw_str(canvas, 2, 10, "Acton Drive");
        canvas_set_font(canvas, FontSecondary);

        char line[48];
        snprintf(line, sizeof(line), "Armed: %s", state->armed ? "YES" : "no (hold OK)");
        canvas_draw_str(canvas, 2, 24, line);

        snprintf(line, sizeof(line), "Throttle: %d", (int)state->current_throttle);
        canvas_draw_str(canvas, 2, 36, line);

        snprintf(line, sizeof(line), "Link: %s  Batt: %d",
                 state->link_ok ? "OK" : "LOST", state->board_battery);
        canvas_draw_str(canvas, 2, 48, line);

        char hint[48];
        snprintf(hint, sizeof(hint), "%s/%s:throttle Bk:stop+exit",
                 button_name(state->button_config.accelerate_button),
                 button_name(state->button_config.brake_button));
        canvas_draw_str(canvas, 2, 63, hint);
    }

    furi_mutex_release(state->mutex);
}

static void input_callback(InputEvent* event, void* ctx) {
    AppState* state = ctx;
    furi_mutex_acquire(state->mutex, FuriWaitForever);

    if(state->screen == ScreenMainMenu) {
        if(event->type == InputTypeShort && event->key == InputKeyBack) {
            state->running = false;
        } else if(event->type == InputTypeShort && event->key == InputKeyUp) {
            state->main_menu_selection = (state->main_menu_selection == 0)
                ? MAIN_MENU_ITEM_COUNT - 1 : state->main_menu_selection - 1;
        } else if(event->type == InputTypeShort && event->key == InputKeyDown) {
            state->main_menu_selection = (state->main_menu_selection + 1) % MAIN_MENU_ITEM_COUNT;
        } else if(event->type == InputTypeShort && event->key == InputKeyOk) {
            if(state->main_menu_selection == 0) state->screen = ScreenMenu;
            else if(state->main_menu_selection == 1) state->screen = ScreenConfig;
            else state->screen = ScreenAbout;
        }
    } else if(state->screen == ScreenConfig) {
        if(event->type == InputTypeShort && event->key == InputKeyBack) {
            state->screen = ScreenMainMenu;
        } else if(event->type == InputTypeShort &&
                  (event->key == InputKeyUp || event->key == InputKeyDown)) {
            state->config_selected_row = 1 - state->config_selected_row;
        } else if(event->type == InputTypeShort &&
                  (event->key == InputKeyLeft || event->key == InputKeyRight)) {
            if(state->config_selected_row == 0) {
                state->button_config.accelerate_button = next_button_skipping(
                    state->button_config.accelerate_button, state->button_config.brake_button);
            } else {
                state->button_config.brake_button = next_button_skipping(
                    state->button_config.brake_button, state->button_config.accelerate_button);
            }
            config_save(&state->button_config); // persist immediately, not just on exit
        }
    } else if(state->screen == ScreenAbout) {
        if(event->type == InputTypeShort && event->key == InputKeyBack) {
            state->screen = ScreenMainMenu;
        }
    } else if(state->screen == ScreenMenu) {
        if(event->type == InputTypeShort && event->key == InputKeyBack) {
            state->screen = ScreenMainMenu;
        } else if(event->type == InputTypeShort && event->key == InputKeyOk) {
            // NOTE: this used to call run_full_scan() directly here, which
            // blocks for several seconds with NO redraw in between - the
            // screen just froze on whatever was last drawn. Routing
            // through ScreenScanning instead lets the main loop render
            // the scanning image BEFORE starting the blocking work.
            state->screen = ScreenScanning;
        } else if(event->type == InputTypeShort && event->key == InputKeyUp) {
            if(found_device_count > 0) {
                selected_device = (selected_device <= 0) ? (int8_t)found_device_count - 1 : selected_device - 1;
            }
        } else if(event->type == InputTypeShort && event->key == InputKeyDown) {
            if(found_device_count > 0) {
                selected_device = (selected_device + 1 >= (int8_t)found_device_count) ? 0 : selected_device + 1;
            }
        } else if(event->type == InputTypeShort && event->key == InputKeyRight) {
            // Gated on d->drivable, NOT just brand type, now that Acton can
            // produce two different kinds of row: a passively-detected,
            // already-paired board (drivable=false, presence-only by
            // design) and an actively-probed, pairing-mode board
            // (drivable=true). Selecting UNIDENTIFIED, Exway (always
            // passive-only), or a passively-detected Acton row does
            // nothing here, on purpose.
            if(selected_device >= 0 && found_devices[selected_device].drivable) {
                state->screen = ScreenPairing;
                state->pairing_in_progress = true;
            }
        }
    } else if(state->screen == ScreenPairing) {
        if(event->type == InputTypeShort && event->key == InputKeyBack) {
            state->screen = ScreenMenu;
        }
    } else if(state->screen == ScreenDrive) {
        if(event->type == InputTypeLong && event->key == InputKeyOk) {
            state->armed = !state->armed;
            if(!state->armed) state->target_throttle = ACTON_BOARD_CENTER;
        } else if(event->type == InputTypePress && event->key == state->button_config.accelerate_button) {
            state->accel_held = true;
        } else if(event->type == InputTypeRelease && event->key == state->button_config.accelerate_button) {
            state->accel_held = false;
        } else if(event->type == InputTypePress && event->key == state->button_config.brake_button) {
            state->brake_held = true;
        } else if(event->type == InputTypeRelease && event->key == state->button_config.brake_button) {
            state->brake_held = false;
        } else if(event->type == InputTypeShort && event->key == InputKeyBack) {
            // Force one neutral frame before leaving - handled in main loop
            state->armed = false;
            state->target_throttle = ACTON_BOARD_CENTER;
            state->screen = ScreenMenu;
        }
    }

    furi_mutex_release(state->mutex);
}

int32_t rogueboard_sniffer_app(void* p) {
    UNUSED(p);

    AppState state = {
        .mutex = furi_mutex_alloc(FuriMutexTypeNormal),
        .running = true,
        .screen = ScreenMainMenu,
        .button_config = {
            .accelerate_button = InputKeyUp,
            .brake_button = InputKeyDown,
        },
        .current_throttle = ACTON_BOARD_CENTER,
        .target_throttle = ACTON_BOARD_CENTER,
        .link_ok = true,
    };

    // Override the defaults above if a saved config exists from a
    // previous run. If none exists (first launch, or a load error),
    // the defaults set above stand.
    config_load(&state.button_config);

    ViewPort* view_port = view_port_alloc();
    view_port_draw_callback_set(view_port, draw_callback, &state);
    view_port_input_callback_set(view_port, input_callback, &state);

    Gui* gui = furi_record_open(RECORD_GUI);
    gui_add_view_port(gui, view_port, GuiLayerFullscreen);

    nrf24_hal_init();
    nrf24_write_register(NRF24_REG_SETUP_AW, 0x03);

    while(state.running) {
        furi_mutex_acquire(state.mutex, FuriWaitForever);
        Screen current_screen = state.screen;
        furi_mutex_release(state.mutex);

        if(current_screen == ScreenScanning) {
            // Render the scanning screen FIRST, then give the GUI thread
            // a moment to actually draw it, before the blocking scan work
            // hogs the CPU. Without this settle delay, view_port_update()
            // just queues a redraw that may never get a chance to run
            // before run_full_scan() starts eating CPU/SPI time.
            view_port_update(view_port);
            furi_delay_ms(150);

            run_full_scan();

            furi_mutex_acquire(state.mutex, FuriWaitForever);
            state.screen = ScreenMenu;
            furi_mutex_release(state.mutex);
            view_port_update(view_port);

        } else if(current_screen == ScreenPairing) {
            // Same fix as ScreenScanning above: render the "searching"
            // frame and let it actually appear before the multi-second
            // blocking acton_pair() call starts.
            view_port_update(view_port);
            furi_delay_ms(150);

            ActonPairOutcome outcome;
            // We choose our own identity byte - no pre-shared secret to match.
            // 0x42 avoids the reserved 0xE3/0xFF values mentioned in acton_protocol.h.
            ActonPairResult result = acton_pair(acton_channel_table, 0x42, &outcome);

            furi_mutex_acquire(state.mutex, FuriWaitForever);
            state.pairing_in_progress = false;
            state.pair_result = result;
            state.pair_outcome = outcome;
            if(result == ActonPairSuccess) {
                acton_drive_init(outcome.operating_address, acton_channel_table, outcome.channel_mhz_offset);
                state.current_throttle = ACTON_BOARD_CENTER;
                state.target_throttle = ACTON_BOARD_CENTER;
                state.armed = false;
                state.link_ok = true;
                state.screen = ScreenDrive;
            }
            furi_mutex_release(state.mutex);

            view_port_update(view_port);
            furi_delay_ms(1500); // let the result message show before continuing

        } else if(current_screen == ScreenDrive) {
            furi_mutex_acquire(state.mutex, FuriWaitForever);

            if(state.armed) {
                if(state.accel_held && !state.brake_held) state.target_throttle = ACTON_BOARD_MIN;
                else if(state.brake_held && !state.accel_held) state.target_throttle = ACTON_BOARD_MAX;
                else state.target_throttle = ACTON_BOARD_CENTER;
            } else {
                state.target_throttle = ACTON_BOARD_CENTER;
            }

            // Ramp current toward target, never snap
            if(state.current_throttle < state.target_throttle) {
                state.current_throttle += THROTTLE_STEP_PER_TICK;
                if(state.current_throttle > state.target_throttle) state.current_throttle = state.target_throttle;
            } else if(state.current_throttle > state.target_throttle) {
                state.current_throttle -= THROTTLE_STEP_PER_TICK;
                if(state.current_throttle < state.target_throttle) state.current_throttle = state.target_throttle;
            }

            uint8_t throttle_byte = (uint8_t)state.current_throttle;
            if(throttle_byte < ACTON_BOARD_MIN) throttle_byte = ACTON_BOARD_MIN;
            if(throttle_byte > ACTON_BOARD_MAX) throttle_byte = ACTON_BOARD_MAX;

            furi_mutex_release(state.mutex);

            uint8_t battery = 0;
            bool ok = acton_send_drive_frame(throttle_byte, &battery);

            furi_mutex_acquire(state.mutex, FuriWaitForever);
            state.link_ok = ok;
            if(ok) state.board_battery = battery;
            if(!ok) {
                // Link appears lost - force neutral and stop acting on input
                // until the connection recovers or the user re-pairs.
                state.armed = false;
                state.target_throttle = ACTON_BOARD_CENTER;
            }
            furi_mutex_release(state.mutex);

            view_port_update(view_port);
            furi_delay_ms(DRIVE_TICK_MS);

        } else {
            view_port_update(view_port);
            furi_delay_ms(100);
        }
    }

    // Final safety frame on exit, if we ever paired - best effort, ignore result.
    uint8_t unused_battery;
    acton_send_drive_frame(ACTON_BOARD_CENTER, &unused_battery);

    nrf24_hal_deinit();
    gui_remove_view_port(gui, view_port);
    furi_record_close(RECORD_GUI);
    view_port_free(view_port);
    furi_mutex_free(state.mutex);

    return 0;
}
