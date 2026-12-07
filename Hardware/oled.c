#include "oled.h"
#include "i2c3.h"
#include "delay.h"

enum {
    OLED_ADDRESS = 0x3c,
    OLED_COMMAND = 0x00,
    OLED_DATA = 0x40,
    OLED_DISPLAY_OFF = 0xae,
    OLED_DISPLAY_ON = 0xaf
};

static struct oled_frame pixels;
/* Half-open intervals. Keep them pending through failed writes and new frames. */
static uint8_t dirty_first[OLED_PAGES], dirty_end[OLED_PAGES];
volatile uint32_t g_oled_payload_bytes;
static bool display_on;

/* Five columns per character, low bit at the first row of an SSD1306 page. */
static const uint8_t font[][5] = {
    {0x3e,0x51,0x49,0x45,0x3e}, {0x00,0x42,0x7f,0x40,0x00}, /* 0, 1 */
    {0x42,0x61,0x51,0x49,0x46}, {0x21,0x41,0x45,0x4b,0x31},
    {0x18,0x14,0x12,0x7f,0x10}, {0x27,0x45,0x45,0x45,0x39},
    {0x3c,0x4a,0x49,0x49,0x30}, {0x01,0x71,0x09,0x05,0x03},
    {0x36,0x49,0x49,0x49,0x36}, {0x06,0x49,0x49,0x29,0x1e},
    {0x7e,0x11,0x11,0x11,0x7e}, {0x7f,0x49,0x49,0x49,0x36}, /* A, B */
    {0x3e,0x41,0x41,0x41,0x22}, {0x7f,0x41,0x41,0x22,0x1c},
    {0x7f,0x49,0x49,0x49,0x41}, {0x7f,0x09,0x09,0x09,0x01},
    {0x3e,0x41,0x49,0x49,0x7a}, {0x7f,0x08,0x08,0x08,0x7f},
    {0x00,0x41,0x7f,0x41,0x00}, {0x20,0x40,0x41,0x3f,0x01},
    {0x7f,0x08,0x14,0x22,0x41}, {0x7f,0x40,0x40,0x40,0x40},
    {0x7f,0x02,0x0c,0x02,0x7f}, {0x7f,0x04,0x08,0x10,0x7f},
    {0x3e,0x41,0x41,0x41,0x3e}, {0x7f,0x09,0x09,0x09,0x06},
    {0x3e,0x41,0x51,0x21,0x5e}, {0x7f,0x09,0x19,0x29,0x46},
    {0x46,0x49,0x49,0x49,0x31}, {0x01,0x01,0x7f,0x01,0x01},
    {0x3f,0x40,0x40,0x40,0x3f}, {0x1f,0x20,0x40,0x20,0x1f},
    {0x3f,0x40,0x38,0x40,0x3f}, {0x63,0x14,0x08,0x14,0x63},
    {0x07,0x08,0x70,0x08,0x07}, {0x61,0x51,0x49,0x45,0x43}
};

static const uint8_t *glyph(char letter)
{
    static const uint8_t blank[5] = {0};
    static const uint8_t dash[5] = {0x08,0x08,0x08,0x08,0x08};
    static const uint8_t dot[5] = {0,0,0x40,0,0};
    static const uint8_t plus[5] = {0x08,0x08,0x3e,0x08,0x08};
    static const uint8_t tilde[5] = {0x08,0x04,0x08,0x10,0x08};
    static const uint8_t percent[5] = {0x23,0x13,0x08,0x64,0x62};
    static const uint8_t colon[5] = {0,0x36,0x36,0,0};
    static const uint8_t bang[5] = {0,0,0x5f,0,0};
    static const uint8_t slash[5] = {0x20,0x10,0x08,0x04,0x02};
    if (letter >= 'a' && letter <= 'z') letter = (char)(letter - 'a' + 'A');
    if (letter >= '0' && letter <= '9') return font[letter - '0'];
    if (letter >= 'A' && letter <= 'Z') return font[10 + letter - 'A'];
    if (letter == '-') return dash;
    if (letter == '.') return dot;
    if (letter == '+') return plus;
    if (letter == '~') return tilde;
    if (letter == '%') return percent;
    if (letter == ':') return colon;
    if (letter == '!') return bang;
    if (letter == '/') return slash;
    return blank;
}

static enum bus_result send_bytes(uint8_t control, const uint8_t *bytes, size_t length)
{
    /* Match the Waveshare 14657 STM32/Python transaction boundaries. */
    for (size_t index = 0; index < length; ++index) {
        enum bus_result result = i2c3_write(OLED_ADDRESS, control, &bytes[index], 1u);
        if (result != BUS_OK) return result;
    }
    return BUS_OK;
}

enum bus_result oled_init(void)
{
    static const uint8_t configuration[] = {
        0x20, 0x02, /* Restore the power-on addressing mode on an MCU-only reset. */
        /* Waveshare 14657 setup, with both scan directions reversed for outward mounting. */
        OLED_DISPLAY_OFF, 0x40, 0xb0, 0xc0, 0x81, 0xff, 0xa0, 0xa6,
        0xa8, 0x1f, 0xd3, 0x00, 0xd5, 0xf0, 0xd9, 0x22,
        0xda, 0x02, 0xdb, 0x49, 0x8d, 0x14,
        /* Adafruit SSD1306 display addressing: replace any cached window. */
        0x20, 0x00, 0x21, 0x00, 0x7f, 0x22, 0x00, 0x03
    };
    display_on = false;
    for (unsigned page = 0; page < OLED_PAGES; ++page) {
        dirty_first[page] = 0u;
        dirty_end[page] = OLED_WIDTH;
    }
    enum bus_result result = send_bytes(OLED_COMMAND, configuration, sizeof configuration);
    if (result == BUS_OK) {
        const uint8_t command = OLED_DISPLAY_ON;
        Delay_ms(200u);
        result = send_bytes(OLED_COMMAND, &command, 1u);
        display_on = result == BUS_OK;
    }
    return result;
}

enum bus_result oled_sleep(void)
{
    const uint8_t command = OLED_DISPLAY_OFF;
    enum bus_result result = send_bytes(OLED_COMMAND, &command, 1u);
    if (result == BUS_OK) display_on = false;
    return result;
}

uint32_t oled_active_remaining_for(uint32_t now, uint32_t last_activity, uint32_t active_ms)
{
    if (!active_ms) return UINT32_MAX;
    const uint32_t elapsed = now - last_activity;
    return elapsed < active_ms ? active_ms - elapsed : 0u;
}

uint32_t oled_active_remaining(uint32_t now, uint32_t last_activity)
{
    return oled_active_remaining_for(now, last_activity, OLED_ACTIVE_MS);
}

static uint32_t scale_column(uint8_t column, unsigned scale)
{
    if (scale == 1u) return column;
    uint32_t scaled = 0;
    const uint32_t repeat = (1u << scale) - 1u;
    for (unsigned row = 0; row < 7u; ++row) {
        if (column & (1u << row)) scaled |= repeat << (row * scale);
    }
    return scaled;
}

void oled_draw_text(struct oled_frame *frame, unsigned x, unsigned page,
                    unsigned scale, const char *text)
{
    if (scale < 1u || scale > 3u || x >= OLED_WIDTH || page >= OLED_PAGES) return;
    const unsigned height = (7u * scale + OLED_PAGE_HEIGHT - 1u) / OLED_PAGE_HEIGHT;
    if (height > OLED_PAGES - page) return;
    const unsigned width = 5u * scale;
    while (*text && width <= OLED_WIDTH - x) {
        const uint8_t *columns = glyph(*text++);
        for (unsigned i = 0; i < 5u; ++i) {
            uint32_t bits = scale_column(columns[i], scale);
            for (unsigned part = 0; part < height; ++part) {
                uint8_t data = (uint8_t)(bits >> (part * OLED_PAGE_HEIGHT));
                for (unsigned repeat = 0; repeat < scale; ++repeat) {
                    frame->page[page + part][x + repeat] = data;
                }
            }
            x += scale;
        }
        if (scale > OLED_WIDTH - x) break;
        x += scale;
    }
}

void oled_set_frame(const struct oled_frame *frame)
{
    for (unsigned page = 0; page < OLED_PAGES; ++page) {
        for (unsigned x = 0; x < OLED_WIDTH; ++x) {
            uint8_t column = frame->page[page][x];
            if (pixels.page[page][x] != column) {
                pixels.page[page][x] = column;
                if (x < dirty_first[page]) dirty_first[page] = (uint8_t)x;
                if (x >= dirty_end[page]) dirty_end[page] = (uint8_t)(x + 1u);
            }
        }
    }
}

enum bus_result oled_flush(unsigned *pages_written)
{
    *pages_written = 0;
    for (unsigned page = 0; page < OLED_PAGES; ++page) {
        const unsigned first = dirty_first[page], end = dirty_end[page];
        if (first >= end) continue;
        const uint8_t window[] = {0x22, (uint8_t)page, (uint8_t)page,
                                  0x21, (uint8_t)first, (uint8_t)(end - 1u)};
        enum bus_result result = send_bytes(OLED_COMMAND, window, sizeof window);
        if (result != BUS_OK) return result;
        result = send_bytes(OLED_DATA, &pixels.page[page][first], end - first);
        if (result != BUS_OK) return result;
        g_oled_payload_bytes += end - first;
        dirty_first[page] = OLED_WIDTH;
        dirty_end[page] = 0u;
        ++*pages_written;
    }
    if (!display_on) {
        const uint8_t command = OLED_DISPLAY_ON;
        enum bus_result result = send_bytes(OLED_COMMAND, &command, 1u);
        if (result != BUS_OK) return result;
        display_on = true;
    }
    return BUS_OK;
}
