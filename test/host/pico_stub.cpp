// Fake PIO and DMA allocators behind pico_stub.h. They follow the Pico SDK:
// a program is placed in the highest free run of instruction slots, removing
// it clears exactly its slots, and the SDK's assertions become counters
// (removing slots that are not loaded, unclaiming what was not claimed).

#include <pico_stub.h>

#include <string.h>

pio_hw_t g_fake_pio_hw[NUM_PIOS];
dma_hw_t g_fake_dma_hw;
fake_pio_t g_fake_pio[NUM_PIOS];
fake_dma_t g_fake_dma;

static uint64_t g_fake_time_us;

void fake_reset(void) {
    memset(g_fake_pio_hw, 0, sizeof g_fake_pio_hw);
    memset(&g_fake_dma_hw, 0, sizeof g_fake_dma_hw);
    memset(g_fake_pio, 0, sizeof g_fake_pio);
    memset(&g_fake_dma, 0, sizeof g_fake_dma);
    g_fake_dma.limit = NUM_DMA_CHANNELS;
    g_fake_time_us = 0;
}

int fake_claimed_sms(int pio_index) {
    int n = 0;
    for (int sm = 0; sm < NUM_PIO_STATE_MACHINES; sm++) n += g_fake_pio[pio_index].sm_claimed[sm];
    return n;
}

int fake_claimed_dma(void) {
    int n = 0;
    for (int ch = 0; ch < NUM_DMA_CHANNELS; ch++) n += g_fake_dma.claimed[ch];
    return n;
}

// ── PIO ────────────────────────────────────────────────────────────────

static uint32_t program_mask(const pio_program_t *program, uint offset) {
    uint32_t run = program->length >= 32 ? 0xffffffffu : ((1u << program->length) - 1u);
    return run << offset;
}

uint pio_get_index(PIO pio) { return (uint)(pio - g_fake_pio_hw); }

int pio_add_program(PIO pio, const pio_program_t *program) {
    fake_pio_t *f = &g_fake_pio[pio_get_index(pio)];
    for (int offset = PIO_INSTRUCTION_COUNT - program->length; offset >= 0; offset--) {
        uint32_t mask = program_mask(program, (uint)offset);
        if ((f->used_mask & mask) == 0) {
            f->used_mask |= mask;
            f->adds++;
            return offset;
        }
    }
    return PICO_ERROR_INSUFFICIENT_RESOURCES;
}

void pio_remove_program(PIO pio, const pio_program_t *program, uint loaded_offset) {
    fake_pio_t *f = &g_fake_pio[pio_get_index(pio)];
    uint32_t mask = program_mask(program, loaded_offset);
    if ((f->used_mask & mask) != mask) f->bad_removes++;
    f->used_mask &= ~mask;
    f->removes++;
}

int pio_claim_unused_sm(PIO pio, bool required) {
    (void)required;
    fake_pio_t *f = &g_fake_pio[pio_get_index(pio)];
    for (int sm = 0; sm < NUM_PIO_STATE_MACHINES; sm++) {
        if (!f->sm_claimed[sm]) {
            f->sm_claimed[sm] = true;
            return sm;
        }
    }
    return -1;
}

void pio_sm_unclaim(PIO pio, uint sm) {
    fake_pio_t *f = &g_fake_pio[pio_get_index(pio)];
    if (sm >= NUM_PIO_STATE_MACHINES || !f->sm_claimed[sm]) {
        f->bad_unclaims++;
        return;
    }
    f->sm_claimed[sm] = false;
}

pio_sm_config pio_get_default_sm_config(void) { return pio_sm_config{}; }
void sm_config_set_wrap(pio_sm_config *, uint, uint) {}
void sm_config_set_sideset(pio_sm_config *, uint, bool, bool) {}
void sm_config_set_out_pins(pio_sm_config *, uint, uint) {}
void sm_config_set_set_pins(pio_sm_config *, uint, uint) {}
void sm_config_set_in_pins(pio_sm_config *, uint) {}
void sm_config_set_sideset_pins(pio_sm_config *, uint) {}
void sm_config_set_in_shift(pio_sm_config *, bool, bool, uint) {}
void sm_config_set_out_shift(pio_sm_config *, bool, bool, uint) {}
void sm_config_set_clkdiv(pio_sm_config *, float) {}

int pio_sm_init(PIO, uint, uint, const pio_sm_config *) { return 0; }
void pio_sm_set_pindirs_with_mask(PIO, uint, uint32_t, uint32_t) {}
void pio_sm_set_enabled(PIO, uint, bool) {}
void pio_sm_restart(PIO, uint) {}
void pio_sm_clear_fifos(PIO, uint) {}
bool pio_interrupt_get(PIO, uint) { return false; }
void pio_interrupt_clear(PIO, uint) {}
uint pio_get_dreq(PIO pio, uint sm, bool is_tx) { return pio_get_index(pio) * 8u + sm + (is_tx ? 0u : 4u); }
void pio_gpio_init(PIO, uint) {}

// ── DMA ────────────────────────────────────────────────────────────────

int dma_claim_unused_channel(bool required) {
    (void)required;
    for (int ch = 0; ch < g_fake_dma.limit && ch < NUM_DMA_CHANNELS; ch++) {
        if (!g_fake_dma.claimed[ch]) {
            g_fake_dma.claimed[ch] = true;
            return ch;
        }
    }
    return -1;
}

void dma_channel_unclaim(uint channel) {
    if (channel >= NUM_DMA_CHANNELS || !g_fake_dma.claimed[channel]) {
        g_fake_dma.bad_unclaims++;
        return;
    }
    g_fake_dma.claimed[channel] = false;
}

void dma_channel_abort(uint) {}
bool dma_channel_is_busy(uint) { return false; }

// ── GPIO, clocks and time ──────────────────────────────────────────────

void gpio_init(uint) {}
void gpio_set_dir(uint, bool) {}
void gpio_pull_up(uint) {}
void gpio_disable_pulls(uint) {}
void gpio_put(uint, bool) {}
bool gpio_get(uint) { return true; }
void gpio_set_function(uint, int) {}

uint32_t clock_get_hz(int) { return 125000000u; }

// Every read advances the clock, so a timeout loop always ends.
uint64_t time_us_64(void) { return g_fake_time_us += 10; }
void sleep_us(uint64_t us) { g_fake_time_us += us; }
