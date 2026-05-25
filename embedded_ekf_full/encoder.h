// encoder.h – ADC ping-pong DMA + quadrature decode.  Owned by Core 0.
//
// The DMA IRQ handler is short and runs on Core 0's NVIC.  Quadrature
// decoding happens in encoder_drain(), called from the main loop whenever
// a buffer half completes.  No locks needed — the DMA IRQ and the main
// loop are both on Core 0, so the IRQ is the only preemption source and
// the flag/count pair is naturally consistent under an interrupt-mask
// critical section.
#pragma once

#include <stdint.h>

// One-time hardware initialisation.  Must be called from Core 0 before
// signalling Core 1 — the DMA_IRQ_0 handler is installed on the caller's
// NVIC, so calling from Core 1 would route encoder interrupts there.
void encoder_init();

// Drain any DMA halves that have completed since the last call, run the
// quadrature state machine, and accumulate the tick count.  Returns the
// number of buffer halves consumed (0, 1, or 2).  Safe to call from the
// main loop on every iteration — it's lock-free and returns immediately
// when no half is ready.
unsigned encoder_drain();

// Atomically read the latest decoded state.  The mask/restore guards
// against the DMA IRQ landing between the two field reads.
struct EncoderState {
    int32_t  count;          // signed cumulative ticks (4× quadrature)
    uint32_t total_edges;
    uint32_t invalid_transitions;
};
void encoder_snapshot(EncoderState& out);
