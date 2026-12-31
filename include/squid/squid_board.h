/** @file
 * SQUID: a board description, for squid_display_create() (squid_display.h).
 *
 * SPDX-License-Identifier: MIT
 */
#pragma once

#include "squid_engine.h"
#include "squid_power.h"
#include "squid_scan.h"
#include "squid_timing.h"
#include "squid_types.h"
#include "squid_waveform.h"

#ifdef __cplusplus
extern "C" {
#endif

/** The waveforms the refresh types drive with. They must stay valid. */
typedef struct {
    const squid_waveform_t* full;    /**< its GC16, for SQUID_REFRESH_FULL and _CLEAR; required */
    const squid_waveform_t* partial; /**< its GC16, for SQUID_REFRESH_PARTIAL; NULL: `full` */
    const squid_waveform_t* fast;    /**< its DU, for SQUID_REFRESH_FAST; NULL: `full` */
} squid_display_waveforms_t;

/** What the display tells the board before a FAST or PARTIAL update
 * (squid_board_t.get_panel_care). */
typedef struct {
    int mode;                              /**< SQUID_MODE_* of the update */
    int temperature_celsius;               /**< the table was chosen for this */
    const squid_waveform_phases_t* phases; /**< the table it drives with (squid_waveform.h reads it) */
} squid_panel_care_request_t;

/** What a panel needs beside its tables. All zero: nothing. */
typedef struct {
    squid_neighbour_drive_t neighbours; /**< for this update; `frames` or `reach` 0: none */
    /** Frames at 0 V, with VCOM on, that the panel is owed after an update that
     * drove neighbours: squid_display_rest() scans them. 0: none. */
    uint16_t rest_frames;
    /** After so many such updates without a whole rest, neighbours are left
     * alone until there was one. 0: no limit. */
    uint8_t updates_without_rest_max;
} squid_panel_care_t;

/**
 * A board: how its panel is wired, powered and driven. Meant to be a constant
 * (`static const` in C, `constexpr` in C++), so it stays in flash.
 */
typedef struct squid_board {
    const squid_panel_timing_t* panel; /**< a preset (squid_timing.h) or the board's own.
                                        * The width must be a multiple of 32, and
                                        * width x height of 64. */
    squid_scan_pins_t pins;            /**< where the panel signals are wired */
    squid_code_packing_t packing;      /**< pixel order on the data bus */

    void* context; /**< passed to the functions below */
    /**
     * Creates the panel's power supply, with the panel unpowered, and fills in
     * its functions: from a power chip driver (squid_tps65185_create_ops()) or
     * the board's own. power_on, power_off and set_output_enable are required.
     * Called once, by squid_display_create(); the display calls `destroy`.
     * Return an error if the supply cannot drive the VCOM asked for. On an
     * error, leave the panel unpowered and free everything: `destroy` is not
     * called.
     */
    squid_err_t (*create_power)(void* context, const squid_power_options_t* options,
                                squid_power_ops_t* power_out);
    /** The waveforms to drive with. Called once, by squid_display_create(). */
    squid_err_t (*get_waveforms)(void* context, squid_display_waveforms_t* waveforms_out);
    /** Optional. Called first by squid_display_create(): makes the power supply
     * reachable and switches the panel's outputs off. */
    squid_err_t (*prepare)(void* context);
    /** Optional. The panel's temperature, which selects the waveform table.
     * Called with the panel powered. Without it, or until a reading succeeds,
     * 25 °C is assumed; after that a failed reading keeps the last good one. */
    squid_err_t (*read_temperature)(void* context, int* celsius_out);
    /** Optional. Called before each SQUID_REFRESH_FAST and _PARTIAL: what this
     * panel needs in that update beside the table's drive, and after it.
     * `care_out` comes all zero. Without it nothing is added to any update. */
    void (*get_panel_care)(void* context, const squid_panel_care_request_t* request, squid_panel_care_t* care_out);
} squid_board_t;

#ifdef __cplusplus
}
#endif
