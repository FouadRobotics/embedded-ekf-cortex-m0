// encoder.cpp – Core 0 ADC/DMA/quadrature pipeline.
//
// ── Pacing ────────────────────────────────────────────────────────────────
// ADC round-robin at 250 kHz/channel.  Two DMA channels chain to each
// other; when the active channel finishes its BUFFER_SAMPLES transfer, it
// triggers IRQ0 and chains to the other channel — zero sample gap, zero
// CPU work in the data path.
//
// ── Quadrature ────────────────────────────────────────────────────────────
// Identical algorithm to the reference wheel_encoder_rp2040 sketch:
//   • offset-subtracted hysteresis comparator on each channel
//   • DELAY_LEN-deep ring buffer aligns channel B with A (mechanical skew)
//   • state = (A << 1) | B_delayed
//   • on invalid 2-step transitions we DO NOT advance prev_state, so the
//     next valid single-step edge resyncs the state machine.

#include <Arduino.h>
#include "hardware/adc.h"
#include "hardware/dma.h"
#include "hardware/irq.h"
#include "hardware/sync.h"
#include "pico/time.h"
#include "config.h"
#include "encoder.h"

// ── Quadrature lookup tables ──────────────────────────────────────────────
// Index = (prev_state << 2) | new_state.  4 bits, 0..15.
static const int8_t QDR_TABLE[16] = {
  //   new:  00   01   10   11
  /* 00 */    0,  +1,  -1,   0,
  /* 01 */   -1,   0,   0,  +1,
  /* 10 */   +1,   0,   0,  -1,
  /* 11 */    0,  -1,  +1,   0,
};
static const bool QDR_INVALID[16] = {
  false, false, false,  true,
  false, false,  true, false,
  false,  true, false, false,
   true, false, false, false,
};

// ── DMA + buffer state ────────────────────────────────────────────────────
alignas(4) static uint16_t s_buf[2][ENC_BUFFER_SAMPLES];
static int               s_dma_a;
static int               s_dma_b;
static volatile uint8_t  s_half_ready[2] = { 0, 0 };

// ── Decoder state (Core 0 only; IRQ never touches these) ──────────────────
static int     s_dig_a = 0;
static int     s_dig_b = 0;
static int     s_delay_buf[ENC_DELAY_LEN] = {0};
static int     s_delay_idx = 0;
static uint8_t s_prev_state = 0;
static bool    s_primed = false;

// ── Published state (read by EKF on Core 0) ───────────────────────────────
static volatile int32_t  s_count        = 0;
static volatile uint32_t s_total_edges  = 0;
static volatile uint32_t s_invalid      = 0;

// ── DMA IRQ on Core 0 ─────────────────────────────────────────────────────
// Short by design: clear the bank-0 status, rearm the just-finished channel
// (length only; chain_to handles the address swap), set the ready flag.
static void __not_in_flash_func(enc_dma_irq)() {
    if (dma_hw->ints0 & (1u << s_dma_a)) {
        dma_hw->ints0 = 1u << s_dma_a;
        dma_channel_set_write_addr (s_dma_a, s_buf[0],            false);
        dma_channel_set_trans_count(s_dma_a, ENC_BUFFER_SAMPLES,  false);
        s_half_ready[0] = 1;
    }
    if (dma_hw->ints0 & (1u << s_dma_b)) {
        dma_hw->ints0 = 1u << s_dma_b;
        dma_channel_set_write_addr (s_dma_b, s_buf[1],            false);
        dma_channel_set_trans_count(s_dma_b, ENC_BUFFER_SAMPLES,  false);
        s_half_ready[1] = 1;
    }
}

// ── Process one completed half-buffer ─────────────────────────────────────
// Loop is tight (~128 iterations × ~10 cycles) → typically < 15 µs.
static void __not_in_flash_func(process_half)(uint8_t h) {
    uint16_t* buf = s_buf[h];

    int      dig_a       = s_dig_a;
    int      dig_b       = s_dig_b;
    int      delay_idx   = s_delay_idx;
    uint8_t  prev_state  = s_prev_state;
    int32_t  local_count = s_count;
    uint32_t local_edges = s_total_edges;
    uint32_t local_inv   = s_invalid;

    for (unsigned i = 0; i < ENC_BUFFER_SAMPLES; i += 2) {
        int val_a = (int)(buf[i]     & 0x0FFF) - ENC_OFFSET_A;
        int val_b = (int)(buf[i + 1] & 0x0FFF) - ENC_OFFSET_B;

        if      (val_a > ENC_HIGH_TH) dig_a = 1;
        else if (val_a < ENC_LOW_TH)  dig_a = 0;
        if      (val_b > ENC_HIGH_TH) dig_b = 1;
        else if (val_b < ENC_LOW_TH)  dig_b = 0;

        s_delay_buf[delay_idx] = dig_b;
        delay_idx = (delay_idx + 1) % ENC_DELAY_LEN;
        int aligned_b = s_delay_buf[delay_idx];

        uint8_t state = (uint8_t)((dig_a << 1) | aligned_b);
        if (state != prev_state) {
            uint8_t idx = (uint8_t)((prev_state << 2) | state);
            if (QDR_INVALID[idx]) {
                local_inv++;
                // Do NOT advance prev_state — wait for a clean single-step.
            } else {
                local_count += QDR_TABLE[idx];
                local_edges++;
                prev_state = state;
            }
        }
    }

    s_dig_a       = dig_a;
    s_dig_b       = dig_b;
    s_delay_idx   = delay_idx;
    s_prev_state  = prev_state;

    // Single-word publishes — IRQ is the only other writer (and it doesn't
    // touch these), so plain stores are sufficient.
    s_count       = local_count;
    s_total_edges = local_edges;
    s_invalid     = local_inv;
}

// ── Prime from the very first half so we don't manufacture phantom edges ──
static void __not_in_flash_func(prime_from_first_half)(uint8_t h) {
    uint16_t* buf = s_buf[h];
    int init_a = (int)(buf[0] & 0x0FFF) - ENC_OFFSET_A;
    int init_b = (int)(buf[1] & 0x0FFF) - ENC_OFFSET_B;
    s_dig_a = (init_a > 0) ? 1 : 0;
    s_dig_b = (init_b > 0) ? 1 : 0;
    for (int i = 0; i < ENC_DELAY_LEN; i++) s_delay_buf[i] = s_dig_b;
    s_delay_idx  = 0;
    s_prev_state = (uint8_t)((s_dig_a << 1) | s_dig_b);
    s_primed     = true;
}

// ── Public API ────────────────────────────────────────────────────────────

void encoder_init() {
    adc_init();
    adc_gpio_init(ENC_ADC_PIN_A);
    adc_gpio_init(ENC_ADC_PIN_B);
    adc_set_clkdiv((float)ENC_ADC_CLKDIV);
    adc_set_round_robin((1u << ENC_ADC_CH_A) | (1u << ENC_ADC_CH_B));
    adc_select_input(ENC_ADC_CH_A);
    adc_fifo_setup(true, true, 1, false, false);
    adc_fifo_drain();

    s_dma_a = dma_claim_unused_channel(true);
    s_dma_b = dma_claim_unused_channel(true);

    dma_channel_config ca = dma_channel_get_default_config(s_dma_a);
    channel_config_set_transfer_data_size(&ca, DMA_SIZE_16);
    channel_config_set_read_increment(&ca, false);
    channel_config_set_write_increment(&ca, true);
    channel_config_set_dreq(&ca, DREQ_ADC);
    channel_config_set_chain_to(&ca, s_dma_b);

    dma_channel_config cb = dma_channel_get_default_config(s_dma_b);
    channel_config_set_transfer_data_size(&cb, DMA_SIZE_16);
    channel_config_set_read_increment(&cb, false);
    channel_config_set_write_increment(&cb, true);
    channel_config_set_dreq(&cb, DREQ_ADC);
    channel_config_set_chain_to(&cb, s_dma_a);

    dma_channel_configure(s_dma_a, &ca, s_buf[0], &adc_hw->fifo,
                          ENC_BUFFER_SAMPLES, false);
    dma_channel_configure(s_dma_b, &cb, s_buf[1], &adc_hw->fifo,
                          ENC_BUFFER_SAMPLES, false);

    dma_channel_set_irq0_enabled(s_dma_a, true);
    dma_channel_set_irq0_enabled(s_dma_b, true);
    irq_set_exclusive_handler(DMA_IRQ_0, enc_dma_irq);
    irq_set_priority(DMA_IRQ_0, 0);   // highest available
    irq_set_enabled(DMA_IRQ_0, true);

    dma_channel_start(s_dma_a);
    adc_run(true);
}

unsigned __not_in_flash_func(encoder_drain)() {
    unsigned consumed = 0;

    for (uint8_t h = 0; h < 2; ++h) {
        if (!s_half_ready[h]) continue;

        if (!s_primed) prime_from_first_half(h);
        else           process_half(h);

        s_half_ready[h] = 0;
        ++consumed;
    }
    return consumed;
}

void encoder_snapshot(EncoderState& out) {
    // Mask the DMA IRQ briefly so all three fields come from the same
    // process_half() epoch.  The IRQ itself doesn't write these — only
    // its callee process_half() does, and process_half() runs in this
    // very thread — but masking still costs us nothing and is robust to
    // future refactors that move work into the IRQ.
    uint32_t save = save_and_disable_interrupts();
    out.count               = s_count;
    out.total_edges         = s_total_edges;
    out.invalid_transitions = s_invalid;
    restore_interrupts(save);
}
