/*
 * SQUID: squid_neighbour_drive_t (squid_engine.h), every pixel of every frame
 * against the rule worked out pixel by pixel.
 *
 * SPDX-License-Identifier: MIT
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "squid/squid_engine.h"
#include "squid/squid_epdiy_waveforms.h"

#define WIDTH 192
#define HEIGHT 40
#define MAX_FRAMES 96

#define CHECK(condition)                                                     \
    do {                                                                     \
        if (!(condition)) {                                                  \
            fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #condition); \
            exit(1);                                                         \
        }                                                                    \
    } while (0)

typedef struct {
    uint8_t codes[MAX_FRAMES][HEIGHT][WIDTH];
    uint32_t sum; /* of all codes and where they are */
    int count;
} capture_t;

static squid_err_t capture_frame(void* context, const uint8_t* const* rows, int row_count, int repeat) {
    capture_t* capture = context;
    for (; repeat > 0; repeat--) {
        CHECK(capture->count < MAX_FRAMES && row_count == HEIGHT);
        for (int y = 0; y < HEIGHT; y++) {
            for (int x = 0; x < WIDTH; x++) {
                capture->codes[capture->count][y][x] = rows[y][x / 4] >> (x % 4 * 2) & 3; /* SQUID_PACKING_FIRST_PIXEL_LOW_BITS */
                capture->sum = capture->sum * 31 + capture->codes[capture->count][y][x];
            }
        }
        capture->count++;
    }
    return SQUID_OK;
}

static uint8_t level_at(const uint8_t* image, int x, int y) {
    return image[y * (WIDTH / 2) + x / 2] >> (x % 2 * 4) & 0x0F;
}

static void set_level(uint8_t* image, int x, int y, int level) {
    uint8_t* pair = &image[y * (WIDTH / 2) + x / 2];
    *pair = (uint8_t)(x % 2 ? (*pair & 0x0F) | level << 4 : (*pair & 0xF0) | level);
}

/* The drive of `from` -> `to` in the frames of the update: as the table has it,
 * or from its first push when everything starts at once. Returns the frame
 * after its last push. */
static int sequence_of(const squid_waveform_phases_t* phases, int from, int to, bool at_once, uint8_t* codes) {
    int first = -1;
    int end = 0;
    memset(codes, 0, MAX_FRAMES);
    for (int phase = 0; phase < squid_waveform_phase_count(phases); phase++) {
        uint8_t code = (uint8_t)squid_waveform_drive_code(phases, phase, (uint8_t)from, (uint8_t)to);
        if (code == SQUID_DRIVE_HOLD) continue;
        if (first < 0) first = at_once ? phase : 0;
        codes[phase - first] = code;
        end = phase - first + 1;
    }
    return end;
}

static squid_neighbour_drive_t drive;
static int celsius;
static bool at_once;
#define BACKGROUND (drive.level)

/* Strokes and boxes, and a patch of dithered gray: every other pixel of every other row. */
static void random_text(uint8_t* image, const int* levels, int level_count, int strokes) {
    memset(image, BACKGROUND * 0x11, WIDTH / 2 * HEIGHT);
    for (int i = 0; i < strokes; i++) {
        int x = rand() % WIDTH, y = rand() % HEIGHT, w = 1 + rand() % 9, h = 1 + rand() % 5;
        int level = levels[rand() % level_count] ^ BACKGROUND;
        for (int dy = 0; dy < h && y + dy < HEIGHT; dy++) {
            for (int dx = 0; dx < w && x + dx < WIDTH; dx++) set_level(image, x + dx, y + dy, level);
        }
    }
    const int left = rand() % WIDTH, top = rand() % HEIGHT;
    for (int y = top; y < HEIGHT && y < top + 12; y += 2) {
        for (int x = left; x < WIDTH && x < left + 40; x += 2) set_level(image, x, y, BACKGROUND ^ 0xF);
    }
}

static bool new_single_dot(const uint8_t* glass, const uint8_t* target, int x, int y) {
    return level_at(glass, x, y) == BACKGROUND && level_at(target, x, y) != BACKGROUND &&
           (x == 0 || level_at(target, x - 1, y) == BACKGROUND) &&
           (x == WIDTH - 1 || level_at(target, x + 1, y) == BACKGROUND);
}

/* One update of `engine`, checked pixel by pixel. Returns how many neighbours were driven. */
static int check_update(squid_engine_t* engine, const uint8_t* target, int mode, const squid_rect_t* area,
                        bool uses_marking_index, bool with_drive) {
    static uint8_t glass[WIDTH / 2 * HEIGHT];
    static capture_t got;
    memcpy(glass, squid_engine_glass_state(engine), sizeof(glass));
    got.count = 0;
    const squid_frame_sink_t sink = {.context = &got, .scan_frame = capture_frame};
    const squid_update_request_t request = {
        .target_image = target,
        .waveform = squid_waveform_epdiy_ED047TC2(),
        .mode = mode,
        .temperature_celsius = celsius,
        .area = area,
        .flags = at_once ? SQUID_UPDATE_START_ALL_TRANSITIONS_AT_ONCE : 0,
        .neighbours = with_drive ? &drive : NULL};
    squid_update_stats_t stats;
    CHECK(squid_engine_update(engine, &request, &sink, &stats) == SQUID_OK);

    const squid_waveform_phases_t* phases = squid_waveform_find_phases(request.waveform, mode, celsius);
    uint8_t like[MAX_FRAMES];
    const int like_end = sequence_of(phases, drive.like_from, drive.level, at_once, like);
    CHECK(like_end > 0);
    /* The last `frames` frames from the first push on. */
    int like_first = 0;
    while (!like[like_first]) like_first++;
    int kept_from = like_end - drive.frames;
    if (kept_from < like_first) kept_from = like_first;
    memset(like, 0, (size_t)kept_from);

    int neighbours = 0;
    for (int y = 0; y < HEIGHT; y++) {
        for (int x = 0; x < WIDTH; x++) {
            const bool inside = !area || (y >= area->top && y < area->top + area->height && x >= area->left &&
                                          x < area->left + area->width);
            const int from = level_at(glass, x, y);
            const int to = inside ? level_at(target, x, y) : from;
            uint8_t expected[MAX_FRAMES] = {0};
            if (from != to) sequence_of(phases, from, to, at_once, expected);
            bool near = false;
            for (int near_y = y - drive.reach; near_y <= y + drive.reach; near_y++) {
                for (int near_x = x - drive.reach; near_x <= x + drive.reach; near_x++) {
                    if (near_x < 0 || near_x >= WIDTH || near_y < 0 || near_y >= HEIGHT) continue;
                    if (area && (near_y < area->top || near_y >= area->top + area->height || near_x < area->left ||
                                 near_x >= area->left + area->width)) {
                        continue;
                    }
                    if (drive.around & SQUID_AROUND_ERASED) {
                        near |= level_at(glass, near_x, near_y) != BACKGROUND &&
                                level_at(target, near_x, near_y) == BACKGROUND;
                    }
                    if (drive.around & SQUID_AROUND_SINGLE_DOTS) near |= new_single_dot(glass, target, near_x, near_y);
                }
            }
            near = near && inside && from == BACKGROUND && to == BACKGROUND && !uses_marking_index && with_drive;
            if (near) memcpy(expected, like, sizeof(expected));
            neighbours += near;
            /* The table as it is loses the phases before the first drive of any pixel. */
            const int skipped = stats.skipped_phases;
            for (int frame = 0; frame < skipped; frame++) CHECK(expected[frame] == 0);
            for (int frame = 0; frame < got.count; frame++) CHECK(got.codes[frame][y][x] == expected[frame + skipped]);
            for (int frame = got.count + skipped; frame < MAX_FRAMES; frame++) CHECK(expected[frame] == 0);
        }
    }
    CHECK(stats.neighbours_driven == (neighbours > 0));
    CHECK(memcmp(squid_engine_glass_state(engine), target, sizeof(glass)) == 0 || area);
    return neighbours;
}

/* Three updates on one engine: a later one must not see the marks of the one
 * before, with or without a drive of its own. */
static int run_case(int mode, const int* levels, int level_count, int strokes, const squid_rect_t* area,
                    bool uses_marking_index) {
    static _Alignas(16) uint8_t target[WIDTH / 2 * HEIGHT];
    static _Alignas(16) uint8_t transitions[WIDTH * HEIGHT];
    squid_engine_t* engine = NULL;
    const squid_engine_config_t config = {
        .width = WIDTH, .height = HEIGHT, .use_transition_buffer = true, .transition_buffer = transitions};
    CHECK(squid_engine_create(&config, &engine) == SQUID_OK);
    random_text(squid_engine_glass_state(engine), levels, level_count, strokes);
    int neighbours = 0;
    for (int update = 0; update < 3; update++) {
        memset(transitions, 0xF0, sizeof(transitions)); /* what is not written must not be driven */
        random_text(target, levels, level_count, strokes);
        if (uses_marking_index) {
            set_level(squid_engine_glass_state(engine), 50, 20, 14 ^ BACKGROUND);
            set_level(target, 50, 20, 1 ^ BACKGROUND);
        }
        neighbours += check_update(engine, target, mode, area, uses_marking_index, update != 1);
    }
    squid_engine_destroy(engine);
    return neighbours;
}

/* Without a transition buffer, and when every pixel is driven, the request's
 * neighbour drive changes nothing. */
static void check_ignored(bool transition_buffer, unsigned flags) {
    static _Alignas(16) uint8_t target[WIDTH / 2 * HEIGHT];
    static const int text[] = {0, 5, 12, 15, 15};
    static capture_t got;
    uint32_t sums[2];
    drive = (squid_neighbour_drive_t){.level = 15, .like_from = 0, .frames = 5, .reach = 2, .around = SQUID_AROUND_ERASED};
    for (int with_drive = 0; with_drive < 2; with_drive++) {
        squid_engine_t* engine = NULL;
        const squid_engine_config_t config = {.width = WIDTH, .height = HEIGHT, .use_transition_buffer = transition_buffer};
        CHECK(squid_engine_create(&config, &engine) == SQUID_OK);
        srand(11);
        random_text(squid_engine_glass_state(engine), text, 5, 30);
        random_text(target, text, 5, 30);
        got.count = 0;
        got.sum = 0;
        const squid_frame_sink_t sink = {.context = &got, .scan_frame = capture_frame};
        const squid_update_request_t request = {.target_image = target,
                                                .waveform = squid_waveform_epdiy_ED047TC2(),
                                                .mode = SQUID_MODE_GC16,
                                                .temperature_celsius = 24,
                                                .flags = flags,
                                                .neighbours = with_drive ? &drive : NULL};
        squid_update_stats_t stats;
        CHECK(squid_engine_update(engine, &request, &sink, &stats) == SQUID_OK);
        CHECK(!stats.neighbours_driven && got.count > 0);
        sums[with_drive] = got.sum;
        squid_engine_destroy(engine);
    }
    CHECK(sums[0] == sums[1]);
}

int main(void) {
    check_ignored(false, SQUID_UPDATE_START_ALL_TRANSITIONS_AT_ONCE);
    check_ignored(true, SQUID_UPDATE_DRIVE_ALL_PIXELS);
    static const int black_white[] = {0, 15, 15};
    static const int text[] = {0, 5, 12, 15, 15};
    static const squid_rect_t part = {.left = 24, .top = 7, .width = 48, .height = 21};
    static const squid_rect_t words = {.left = 32, .top = 7, .width = 32, .height = 21}; /* whole 32-bit words */
    int neighbours = 0;
    srand(3);
    for (int round = 0; round < 96; round++) {
        drive.level = round % 2 ? SQUID_LEVEL_WHITE : SQUID_LEVEL_BLACK;
        drive.like_from = drive.level ^ 0xF;
        drive.reach = (uint8_t)(1 + round / 2 % SQUID_NEIGHBOUR_REACH_MAX);
        drive.around = (uint8_t)(1 + round / 6 % 3); /* erased, single dots, both */
        drive.frames = (uint8_t)(round % 5 == 4 ? 255 : 1 + round % 9);
        celsius = round % 4 < 2 ? 24 : 22; /* at 22, black -> white begins toward black */
        at_once = round / 12 % 2 == 0;
        const int strokes = 1 + round / 2 * 2;
        neighbours += run_case(SQUID_MODE_DU, black_white, 3, strokes, NULL, false);
        neighbours += run_case(SQUID_MODE_GC16, text, 5, strokes, NULL, false);
        neighbours += run_case(SQUID_MODE_GC16, text, 5, strokes, &part, false);
        neighbours += run_case(SQUID_MODE_GC16, text, 5, strokes, &words, false);
        /* An image that makes the transition the marks borrow goes out right, without them. */
        CHECK(run_case(SQUID_MODE_GC16, text, 5, strokes, NULL, true) == 0);
    }
    CHECK(neighbours > 1000);
    printf("neighbour drive: %d neighbours PASS\n", neighbours);
    return 0;
}
