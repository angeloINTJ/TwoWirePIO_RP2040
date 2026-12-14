// Host stand-ins for the parts of the Pico SDK that WirePIOTransport and
// i2c.pio.h use, so the transport compiles and runs on a PC.
//
// The register blocks are plain memory. The PIO and DMA allocators are fakes
// that record what was loaded and claimed, so a test can check that the
// shared I2C program stays loaded while a bus still runs it.

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>   // pico/stdlib.h brings it in on the real SDK

// Three PIO blocks, as on the RP2350, so a test can reach pio2.
#ifndef NUM_PIOS
#define NUM_PIOS 3
#endif
#define NUM_PIO_STATE_MACHINES 4
#define PIO_INSTRUCTION_COUNT 32
#define NUM_DMA_CHANNELS 12

#define PICO_NO_HARDWARE 0
#define PICO_PIO_VERSION 0
#define PICO_ERROR_GENERIC (-2)
#define PICO_ERROR_INSUFFICIENT_RESOURCES (-9)

typedef unsigned int uint;
typedef volatile uint32_t io_rw_32;

// ── PIO ────────────────────────────────────────────────────────────────

typedef struct pio_hw {
    io_rw_32 txf[NUM_PIO_STATE_MACHINES];
    io_rw_32 rxf[NUM_PIO_STATE_MACHINES];
} pio_hw_t;
typedef pio_hw_t *PIO;

extern pio_hw_t g_fake_pio_hw[NUM_PIOS];
#define pio0 (&g_fake_pio_hw[0])
#define pio1 (&g_fake_pio_hw[1])
#define pio2 (&g_fake_pio_hw[2])

typedef struct {
    uint32_t clkdiv, execctrl, shiftctrl, pinctrl;
} pio_sm_config;

typedef struct pio_program {
    const uint16_t *instructions;
    uint8_t length;
    int8_t origin;
    uint8_t pio_version;
} pio_program_t;

uint pio_get_index(PIO pio);
int pio_add_program(PIO pio, const pio_program_t *program);
void pio_remove_program(PIO pio, const pio_program_t *program, uint loaded_offset);
int pio_claim_unused_sm(PIO pio, bool required);
void pio_sm_unclaim(PIO pio, uint sm);

pio_sm_config pio_get_default_sm_config(void);
void sm_config_set_wrap(pio_sm_config *c, uint wrap_target, uint wrap);
void sm_config_set_sideset(pio_sm_config *c, uint bit_count, bool optional, bool pindirs);
void sm_config_set_out_pins(pio_sm_config *c, uint out_base, uint out_count);
void sm_config_set_set_pins(pio_sm_config *c, uint set_base, uint set_count);
void sm_config_set_in_pins(pio_sm_config *c, uint in_base);
void sm_config_set_sideset_pins(pio_sm_config *c, uint sideset_base);
void sm_config_set_in_shift(pio_sm_config *c, bool shift_right, bool autopush, uint push_threshold);
void sm_config_set_out_shift(pio_sm_config *c, bool shift_right, bool autopull, uint pull_threshold);
void sm_config_set_clkdiv(pio_sm_config *c, float div);

int pio_sm_init(PIO pio, uint sm, uint initial_pc, const pio_sm_config *config);
void pio_sm_set_pindirs_with_mask(PIO pio, uint sm, uint32_t pin_dirs, uint32_t pin_mask);
void pio_sm_set_enabled(PIO pio, uint sm, bool enabled);
void pio_sm_restart(PIO pio, uint sm);
void pio_sm_clear_fifos(PIO pio, uint sm);
bool pio_interrupt_get(PIO pio, uint pio_interrupt_num);
void pio_interrupt_clear(PIO pio, uint pio_interrupt_num);
uint pio_get_dreq(PIO pio, uint sm, bool is_tx);
void pio_gpio_init(PIO pio, uint pin);

// ── DMA ────────────────────────────────────────────────────────────────

typedef struct {
    io_rw_32 read_addr;
    io_rw_32 write_addr;
    io_rw_32 transfer_count;
    io_rw_32 ctrl_trig;
} dma_channel_hw_t;

typedef struct {
    dma_channel_hw_t ch[NUM_DMA_CHANNELS];
} dma_hw_t;

extern dma_hw_t g_fake_dma_hw;
#define dma_hw (&g_fake_dma_hw)

#define DMA_CH0_CTRL_TRIG_EN_BITS 0x00000001u
#define DMA_CH0_CTRL_TRIG_DATA_SIZE_BITS 0x0000000cu
#define DMA_CH0_CTRL_TRIG_INCR_READ_BITS 0x00000010u
#define DMA_CH0_CTRL_TRIG_INCR_WRITE_BITS 0x00000020u
#define DMA_CH0_CTRL_TRIG_TREQ_SEL_LSB 15u

int dma_claim_unused_channel(bool required);
void dma_channel_unclaim(uint channel);
void dma_channel_abort(uint channel);
bool dma_channel_is_busy(uint channel);

// ── GPIO, clocks and time ──────────────────────────────────────────────

#define GPIO_IN false
#define GPIO_OUT true
#define GPIO_FUNC_SIO 5
#define GPIO_FUNC_PIO0 6
#define GPIO_FUNC_PIO1 7
#define GPIO_FUNC_PIO2 8

void gpio_init(uint gpio);
void gpio_set_dir(uint gpio, bool out);
void gpio_pull_up(uint gpio);
void gpio_disable_pulls(uint gpio);
void gpio_put(uint gpio, bool value);
bool gpio_get(uint gpio);
void gpio_set_function(uint gpio, int fn);

#define clk_sys 5
uint32_t clock_get_hz(int clk_index);

uint64_t time_us_64(void);
void sleep_us(uint64_t us);
static inline void tight_loop_contents(void) {}

// ── What the fakes recorded, for the tests ─────────────────────────────

typedef struct {
    uint32_t used_mask;                          // instruction slots marked as loaded
    bool sm_claimed[NUM_PIO_STATE_MACHINES];
    int adds;                                    // pio_add_program calls that loaded
    int removes;                                 // pio_remove_program calls
    int bad_removes;                             // removals of slots not marked as loaded
    int bad_unclaims;                            // unclaims of a state machine not claimed
} fake_pio_t;

typedef struct {
    bool claimed[NUM_DMA_CHANNELS];
    int limit;                                   // channels the fake hands out (default: all)
    int bad_unclaims;
} fake_dma_t;

extern fake_pio_t g_fake_pio[NUM_PIOS];
extern fake_dma_t g_fake_dma;

void fake_reset(void);
int fake_claimed_sms(int pio_index);
int fake_claimed_dma(void);
