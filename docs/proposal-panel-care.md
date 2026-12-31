# What a panel needs beside its tables: a proposal

We agreed that driving the edges of erased pixels stays in our copy, because its numbers belong to one panel. For the numbers that is still right. This proposes a general part without numbers: the engine can drive the **neighbours** of changed pixels, the display can give the panel a **rest at 0 V**, and one optional board function says for each update whether, where and how much. Without that function every update is what it is today, frame for frame.

## Why it should not be only our panel

This is reasoning. We have measured one panel.

- Driving a pixel also moves the ink a little past it.
- A differential update leaves a pixel that keeps its level alone, and no table drives black on black or white on white. What the neighbours pick up stays and adds up.
- A dithered gray is single dots with undriven pixels all round: the worst case.
- A panel that was driven one way needs time at 0 V.

One ED047TC2 (960 x 540) at 24 °C, camera on a stand, % of the black-to-white range (minus: darker than the page around):

| | without | edges driven |
|---|---|---|
| page under a dithered gray plate (1 black dot in 4), after 1 / 3 / 6 visits | −4.5 / −7.0 / −8.7 | +0.3 / +0.3 / −0.3 |
| old text after 11 turns, light page, GC16 | −2.5 to −4.3 (3 runs) | −1.1 to −1.5 (4 runs, 4 to 7 frames) |
| old text / its outline after 11 turns, dark page, GC16 | +2.4 / +2.3 | −0.1 / +0.5 |
| the same, DU | +1.8 / +1.6 | −0.2 / +0.8 |
| the plate again, 21–24 °C table on the 24 °C panel | −2.9 / −5.6 / −7.4 | +2.6 / +2.4 / +1.8 |

The last row is why the numbers should not live in the engine: both tables drive black to white with 21 net frames, and the same share of them goes too far with one. (That table does not belong to a 24 °C panel. The row shows that the result depends on the table, not what happens at 22 °C.) After 200 turns between two dark pages the driven edges differed from the page by −0.29 to +0.25 with half a second at 0 V after each turn, and by +0.33 to +0.60 without (4 runs each). A turn costs 22 ms more on an ESP32-S3 (502 → 524 ms GC16, 326 → 348 ms DU).

## The shape

We compared a table of numbers in `squid_board_t` (cannot follow the waveform table or the temperature without growing), hooks that let board code edit transitions (the transition buffer, row spans and plan become API, and every board repeats 200 lines of bit work), and extra transitions in the waveform format (16 x 16 real ones, no room, and it still cannot say which pixels). Proposed: **a board function returns plain data for one update, and the engine does the search.** Inside one update neighbours are a spare transition index, so the plan, the idle-row skip and the kernels handle them without knowing.

| Part | Where | Decided by |
|---|---|---|
| find neighbours, mark them, add their column to the update's table | `engine.c` | — |
| level, reach, around which pixels, like which drive, how many frames | `squid_neighbour_drive_t` | board, per update |
| frames of rest, updates allowed without one | `squid_panel_care_t` | board |
| when the rest runs | `squid_display_rest()` | application |
| the ED047TC2 numbers | our board file | us |

The search has to be in the engine: it uses each row's changed span and transition bytes while they are in the cache, widens the span and adds to the row's transition set before the plan is made.

```c
/* squid_engine.h */
#define SQUID_NEIGHBOUR_REACH_MAX 3
enum {
    SQUID_AROUND_ERASED = 1u << 0,      /* pixels that turn to `level` */
    SQUID_AROUND_SINGLE_DOTS = 1u << 1, /* new pixels with `level` left and right of them */
};
/* Pixels at `level` that stay there, within `reach` pixels of a changed pixel
 * named by `around`, are driven like a pixel going from `like_from` to `level`:
 * in the last `frames` frames of that drive, same codes in the same frames.
 * Needs a transition buffer; ignored with SQUID_UPDATE_DRIVE_ALL_PIXELS. */
typedef struct {
    uint8_t level, like_from, frames, reach, around;
} squid_neighbour_drive_t;
/* in squid_update_request_t */  const squid_neighbour_drive_t* neighbours; /* NULL: none */
/* in squid_update_stats_t */    bool neighbours_driven;
/* Scans frames that hold every pixel at 0 V, and ends the stream. */
squid_err_t squid_engine_hold(squid_engine_t* engine, const squid_frame_sink_t* sink, int frame_count);

/* squid_board.h */
typedef struct {
    int mode;                              /* SQUID_MODE_* of the update */
    int temperature_celsius;
    const squid_waveform_phases_t* phases; /* the table it drives with */
} squid_panel_care_request_t;
typedef struct {                      /* all zero: nothing */
    squid_neighbour_drive_t neighbours;
    uint16_t rest_frames;             /* at 0 V with VCOM on, owed after neighbours were driven */
    uint8_t updates_without_rest_max; /* then neighbours are left alone until a whole rest; 0: no limit */
} squid_panel_care_t;
/* squid_board_t, optional, last field */
void (*get_panel_care)(void* context, const squid_panel_care_request_t* request, squid_panel_care_t* care_out);

/* squid_display.h */
typedef bool (*squid_keep_going_t)(void* context);
/* Scans the rest that is owed, asking keep_going every few frames. Never powers
 * up. True when none is owed any more. */
bool squid_display_rest(squid_display_t* display, squid_keep_going_t keep_going, void* context);
```

- **Called from:** `display.c:run_refresh()` asks the board for FAST and PARTIAL only and passes the answer on. `engine.c:analyze_rows()` marks; `reschedule_to_start_at_once()` adds the column, and now also makes a plain copy for an update that does not start at once.
- **Default:** no `get_panel_care`, so `neighbours == NULL`. New work: one test per update and one per row of the analysis. The render path, the kernels and the assembly are untouched. Two bit rows (1 KB for 1216 pixels) are allocated by the first update that asks.
- **Why "like a real drive" and not a list of codes:** a neighbour never gets a code that the table does not give a real pixel in that frame; an update's frame numbering (it changes with `SQUID_UPDATE_START_ALL_TRANSITIONS_AT_ONCE`) does not become API; one rule can be tested pixel by pixel. A code list can be one more field later.

## Board code

Ours, complete. The application tells the board which background the screen has.

```c
static void t5s3_panel_care(void* context, const squid_panel_care_request_t* request, squid_panel_care_t* care_out) {
    const t5s3_panel_t* panel = context;
    const bool du = request->mode == SQUID_MODE_DU;
    const uint8_t level = panel->black_background ? SQUID_LEVEL_BLACK : SQUID_LEVEL_WHITE;
    const int share = panel->black_background ? (du ? 7 : 3) : (du ? 8 : 4); /* one ED047TC2, 24 to 27 C */
    const int net = net_frames(request->phases, level ^ 0xF, level);          /* 10 lines over squid_waveform_drive_code() */
    if (net <= 0) return;
    care_out->neighbours = (squid_neighbour_drive_t){level, level ^ 0xF, (uint8_t)(net / share), 2,
                                                     SQUID_AROUND_ERASED | SQUID_AROUND_SINGLE_DOTS};
    care_out->rest_frames = 43;              /* half a second at 85 Hz */
    care_out->updates_without_rest_max = 10; /* not a measured limit */
}
```

With the ED047TC2 table in the repository this gives 7 frames (DU 3) on black and 5 (DU 2) on white. A second panel might answer from a list by temperature, light pages only, one pixel far, no rest: `{SQUID_LEVEL_WHITE, SQUID_LEVEL_BLACK, frames_at(request->temperature_celsius), 1, SQUID_AROUND_ERASED}`. That one is made up: we have no second panel.

## Finding the numbers for a new panel

1. Take `examples/display`: its square moving with PARTIAL and FAST erases pixels at every step. Add a patch of dithered gray that is drawn and erased.
2. `tools/waveform_report` prints each drive's net frames. Start with a quarter of them, reach 2, both classes.
3. Photograph after 1, 3 and 6 rounds, with and without the drive, **in turns, minutes apart**: our control varied by almost a factor of two within one evening.
4. Halve or double the frames until the sign changes. Then 200 rounds with and without the rest.
5. Repeat per mode, background and temperature range of the table.

## Tests and PRs

`test_neighbour_drive.c` checks every code of every frame against the rule worked out pixel by pixel: random text and dither, both backgrounds, DU and GC16, reach 1 to 3, each class, tables as they are and started at once, part areas, also with the SIMD stand-ins. `test_display.c` covers when the board is asked, the rest (owed, cut short, failed, panel off) and the limit.

A prototype on `main` (6fb05a0) passes 14 of 14 host tests; fifteen deliberate faults each fail one; 24 mixed updates without a neighbour drive give the same frames as `main`. On an x86 host a 960 x 540 text page turn takes 1.07 ms without and 1.47 ms with it.

| PR | What | Changed lines |
|---|---|---|
| 1 | `engine.c`: an update can have a table of its own without starting at once; no change in behaviour | about 40 (estimate) |
| 2 | `squid_neighbour_drive_t`: search, marking, column, stats, test | 290 `engine.c`, 45 header, 255 test (prototype) |
| 3 | `squid_engine_hold()`, `squid_display_rest()`, `get_panel_care` | 65 `display.c`, 60 headers and `engine.c`, 130 test (prototype) |
| 4 | `docs/adding-a-board.md`: the section and the steps above | about 80 (estimate) |

The ED047TC2 answer stays in our board file. In the T5S3 board PR it could be an example marked "one panel, 24 °C", if you want it there.

## Weak points

- **One panel, one room temperature.** Physics and one set of measurements; no second panel has run it.
- **The drive goes one way.** Equal frames both ways were worse here (7 and 7: outline +4.6 against +0.5). 200 turns are measured, thousands are not. The limit of 10 is a guess, the battery cost of the rest unmeasured.
- **300 lines in the engine for something off by default.**
- **Two classes of pixels, and only the end of a real drive.** Another panel may need more.
- **A borrowed transition index** (14 → 1 on black, 1 → 14 on white): an update whose own pixels make it runs without neighbours, and the stats say so.
- **Not solved by it:** text that stays in place gets about 6 % lighter in 11 turns with and without the drive; in DU on light pages the outline of old text came out lighter than the page (+2.4, with the numbers above).
- **Not run on hardware in this form.** The device numbers are from our copy, where the same search sits in a different comparison step. The banded path with a row copier is checked by reading only.
