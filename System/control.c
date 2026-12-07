#include "control.h"
bool button_sample(struct button_filter *f, bool pressed)
{
    if (pressed != f->candidate) {
        f->candidate = pressed;
        f->samples = 0;
    }
    if (f->samples < BUTTON_DEBOUNCE_SAMPLES) {
        ++f->samples;
    }
    if (f->samples == BUTTON_DEBOUNCE_SAMPLES && f->stable != f->candidate) {
        f->stable = f->candidate;
        return f->stable;
    }
    return false;
}
enum led_mode led_next_mode(enum led_mode mode)
{
    return (enum led_mode)(((unsigned)mode + 1u) % 3u);
}
