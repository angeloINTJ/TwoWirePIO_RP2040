// Host tests for the I2C program that WirePIOTransport shares between buses.
//
// The program fills all 32 instruction slots of a PIO block, so every bus on
// a block runs the same loaded copy. The rule under test: the program stays
// loaded while any bus on that block still runs it, and is removed exactly
// once, when the last one ends. Run with test/host/run.sh.

#include "WirePIOTransport.h"

#include <cstdio>

static int g_failures = 0;

#define CHECK(cond, what)                                                       \
    do {                                                                        \
        if (!(cond)) {                                                          \
            std::printf("  FAIL: %s  (%s:%d)\n", what, __FILE__, __LINE__);     \
            ++g_failures;                                                       \
        }                                                                       \
    } while (0)

static bool loaded(int pio_index) { return g_fake_pio[pio_index].used_mask == 0xffffffffu; }

static bool start(WirePIOTransport &bus, PIO pio) { return bus.beginGPIO() && bus.beginPIO(pio); }

static void run(const char *name, void (*scenario)()) {
    fake_reset();
    int before = g_failures;
    std::printf("%s\n", name);
    scenario();
    // The scenario's buses are gone by now: nothing they took may be left.
    for (int i = 0; i < NUM_PIOS; i++) {
        CHECK(g_fake_pio[i].bad_removes == 0, "removed a program that was not loaded");
        CHECK(g_fake_pio[i].bad_unclaims == 0, "unclaimed a state machine that was not claimed");
        CHECK(fake_claimed_sms(i) == 0, "every state machine is free once the buses are gone");
        CHECK(!loaded(i), "no program is left loaded once the buses are gone");
    }
    CHECK(g_fake_dma.bad_unclaims == 0, "unclaimed a DMA channel that was not claimed");
    CHECK(fake_claimed_dma() == 0, "every DMA channel is free once the buses are gone");
    std::printf("  %s\n", g_failures == before ? "ok" : "FAILED");
}

// Two buses on pio0: ending the first must not unload the second's program.
static void end_while_another_bus_runs() {
    WirePIOTransport a(2, 3), b(4, 5);
    CHECK(start(a, pio0), "a starts on pio0");
    CHECK(start(b, pio0), "b starts on pio0");
    CHECK(g_fake_pio[0].adds == 1, "the program is loaded once for both buses");
    a.end();
    CHECK(loaded(0), "the program stays loaded while b runs it");
    CHECK(g_fake_pio[0].removes == 0, "nothing is removed while b is active");
    CHECK(b.isPIOActive(), "b is still on PIO");
    b.end();
    CHECK(!loaded(0), "the program is removed after the last bus ends");
    CHECK(g_fake_pio[0].removes == 1, "the program is removed exactly once");
}

// Four buses take every state machine of pio0; a fifth one fails to start,
// and that failure must leave the four running buses alone.
static void no_free_state_machine_while_shared() {
    WirePIOTransport a(2, 3), b(4, 5), c(6, 7), d(8, 9), e(10, 11);
    CHECK(start(a, pio0) && start(b, pio0) && start(c, pio0) && start(d, pio0), "four buses start on pio0");
    CHECK(e.beginGPIO(), "e gets its pins");
    CHECK(!e.beginPIO(pio0), "e finds no free state machine");
    CHECK(!e.isPIOActive(), "e stays on GPIO bit-bang");
    CHECK(loaded(0), "the program stays loaded for the four running buses");
    CHECK(g_fake_pio[0].removes == 0, "the failed start removes nothing");
    CHECK(fake_claimed_sms(0) == 4, "the four running buses keep their state machines");
    a.end();
    b.end();
    c.end();
    d.end();
    CHECK(!loaded(0), "the program is removed after the last bus ends");
    CHECK(g_fake_pio[0].removes == 1, "the program is removed exactly once");
}

// Only three DMA channels: a takes two, b gets one and fails. b must give back
// what it took, and a must keep its program.
static void no_free_dma_channel_while_shared() {
    g_fake_dma.limit = 3;
    WirePIOTransport a(2, 3), b(4, 5);
    CHECK(start(a, pio0), "a starts on pio0");
    CHECK(b.beginGPIO(), "b gets its pins");
    CHECK(!b.beginPIO(pio0), "b finds only one free DMA channel");
    CHECK(loaded(0), "the program stays loaded for a");
    CHECK(g_fake_pio[0].removes == 0, "the failed start removes nothing");
    CHECK(fake_claimed_sms(0) == 1, "b gives back its state machine");
    CHECK(fake_claimed_dma() == 2, "b gives back its DMA channel; a keeps two");
    a.end();
    CHECK(!loaded(0), "the program is removed after a ends");
    CHECK(fake_claimed_dma() == 0, "every DMA channel is free at the end");
}

// After the last bus ends, the next one loads the program again.
static void reload_after_the_last_bus_ends() {
    WirePIOTransport a(2, 3), b(4, 5);
    CHECK(start(a, pio0), "a starts on pio0");
    a.end();
    CHECK(!loaded(0), "the program is removed when a ends");
    CHECK(start(b, pio0), "b starts on pio0");
    CHECK(loaded(0), "b loads the program again");
    CHECK(g_fake_pio[0].adds == 2, "the program was loaded twice in all");
    b.end();
    CHECK(!loaded(0), "the program is removed when b ends");
    CHECK(g_fake_pio[0].removes == 2, "one removal per load");
}

// The first bus on a block fails to start: it must not leave the program
// loaded behind it, and the next bus must load it again.
static void first_bus_fails_to_start() {
    for (int i = 0; i < NUM_PIO_STATE_MACHINES; i++) pio_claim_unused_sm(pio0, false);
    WirePIOTransport a(2, 3), b(4, 5);
    CHECK(a.beginGPIO(), "a gets its pins");
    CHECK(!a.beginPIO(pio0), "a finds no free state machine");
    CHECK(!loaded(0), "the failed start leaves no program loaded");
    for (uint sm = 0; sm < NUM_PIO_STATE_MACHINES; sm++) pio_sm_unclaim(pio0, sm);
    CHECK(start(b, pio0), "b starts once the state machines are free");
    CHECK(loaded(0), "b loads the program again");
    b.end();
    CHECK(!loaded(0), "the program is removed when b ends");
}

// Buses on different blocks share nothing.
static void blocks_are_independent() {
    WirePIOTransport a(2, 3), b(4, 5);
    CHECK(start(a, pio0), "a starts on pio0");
    CHECK(start(b, pio1), "b starts on pio1");
    CHECK(g_fake_pio[0].adds == 1 && g_fake_pio[1].adds == 1, "one copy of the program per block");
    a.end();
    CHECK(!loaded(0), "ending a unloads pio0");
    CHECK(loaded(1), "ending a leaves pio1 loaded");
    b.end();
    CHECK(!loaded(1), "ending b unloads pio1");
}

// Calling end() twice releases nothing twice and leaves a neighbour alone.
static void end_twice() {
    WirePIOTransport a(2, 3), b(4, 5);
    CHECK(start(a, pio0) && start(b, pio0), "a and b start on pio0");
    a.end();
    a.end();
    CHECK(!a.isPIOActive(), "a is off PIO after end()");
    CHECK(loaded(0), "the program stays loaded for b");
    CHECK(fake_claimed_sms(0) == 1, "b keeps its state machine");
    CHECK(g_fake_pio[0].removes == 0, "nothing is removed while b runs");
    b.end();
    CHECK(g_fake_pio[0].removes == 1, "the program is removed once, when b ends");
}

// The first bus on a block gets a state machine but no DMA channel: it must
// remove the program it loaded and give back what it took.
static void first_bus_fails_on_dma() {
    g_fake_dma.limit = 1;
    WirePIOTransport a(2, 3), b(4, 5);
    CHECK(a.beginGPIO(), "a gets its pins");
    CHECK(!a.beginPIO(pio0), "a finds only one free DMA channel");
    CHECK(!loaded(0), "the failed start leaves no program loaded");
    CHECK(g_fake_pio[0].removes == 1, "the program a loaded is removed once");
    CHECK(fake_claimed_sms(0) == 0, "a gives back its state machine");
    CHECK(fake_claimed_dma() == 0, "a gives back its DMA channel");
    g_fake_dma.limit = NUM_DMA_CHANNELS;
    CHECK(start(b, pio0), "b starts once DMA channels are free");
    CHECK(loaded(0), "b loads the program again");
}

// The RP2350 has a third block. Under AddressSanitizer, indexing a per-block
// table sized for two blocks aborts here, so this scenario runs last.
static void third_pio_block() {
    WirePIOTransport a(2, 3);
    CHECK(start(a, pio2), "a starts on pio2");
    CHECK(loaded(2), "the program is loaded on pio2");
    a.end();
    CHECK(!loaded(2), "the program is removed from pio2");
}

int main() {
    std::setvbuf(stdout, nullptr, _IONBF, 0);   // keep every line if a sanitizer stops the run
    run("end while another bus runs", end_while_another_bus_runs);
    run("no free state machine while shared", no_free_state_machine_while_shared);
    run("no free DMA channel while shared", no_free_dma_channel_while_shared);
    run("reload after the last bus ends", reload_after_the_last_bus_ends);
    run("first bus fails to start", first_bus_fails_to_start);
    run("blocks are independent", blocks_are_independent);
    run("end twice", end_twice);
    run("first bus fails on DMA", first_bus_fails_on_dma);
    run("third PIO block (RP2350)", third_pio_block);
    std::printf("\n%d failure(s)\n", g_failures);
    return g_failures == 0 ? 0 : 1;
}
