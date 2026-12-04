// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 lyra XE1POC
#ifndef DSTAR_AMBE_WIRE_H
#define DSTAR_AMBE_WIRE_H

#include <stdbool.h>
#include "ambe2400.h"
#include "dv_frame.h"

void dstar_ambe_wire_encode(const uint8_t bits[DSTAR_AMBE_BITS], uint8_t frame[DSTAR_VOICE_BYTES]);
bool dstar_ambe_wire_decode(const uint8_t frame[DSTAR_VOICE_BYTES], uint8_t bits[DSTAR_AMBE_BITS]);
// The same, and what the two Golay words corrected: *c0 in the first (24, 12) word, *c1 in the second (23, 12) one,
// 0..3 each. False (and the counts left at 4) when the first or second word is beyond correction. The receiver's
// concealment (dstar_ambe_decode_errs) takes the counts as its view of the channel.
bool dstar_ambe_wire_decode_errs(const uint8_t frame[DSTAR_VOICE_BYTES], uint8_t bits[DSTAR_AMBE_BITS], int *c0, int *c1);

#endif
