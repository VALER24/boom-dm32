// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 lyra XE1POC
#ifndef DSTAR_AMBE2400_H
#define DSTAR_AMBE2400_H

#include <stdint.h>
#include "mbe/mbe.h"
#include "mbe/mbe_est.h"

#define DSTAR_AMBE_BITS 49

typedef struct {
	uint8_t l;
	int16_t gamma;
	int16_t logm[MBE_MAXL];
} dstar_ambe_history_t;

typedef struct {
	dstar_ambe_history_t history;
	mbe_est_state_t estimate;
	mbe_state_t synth;
	mbe_frame_t previous, current;
	mbe_params_t params;
	int32_t scratch[MBE_BUF_WORDS];
	// The receiver's view of the channel (dstar_ambe_decode_errs): the running share of corrected bits in the
	// protected words (Q24), the running frame energy and the limit on a frame's summed amplitudes
	uint32_t err_rate;
	uint32_t energy;
	int32_t amp_max;
} dstar_ambe_t;

enum { DSTAR_VOICE_BAD = -1, DSTAR_VOICE_SILENCE, DSTAR_VOICE_OK };

// Raw AMBE fields in priority order, one bit per byte. No FEC or RF assumptions here.
void dstar_ambe_reset(dstar_ambe_t *codec);
int dstar_ambe_unpack(dstar_ambe_history_t *history, const uint8_t bits[DSTAR_AMBE_BITS], mbe_params_t *out);
void dstar_ambe_decode(dstar_ambe_t *codec, const uint8_t bits[DSTAR_AMBE_BITS], int16_t pcm[MBE_FRAME_LEN]);
// The receiver's decode: c0, c1 the bits the two Golay words corrected (dstar_ambe_wire_decode_errs), bits NULL for a
// frame lost or beyond correction. With a clean channel it is dstar_ambe_decode. With errors it conceals the way the
// family's decoders do (the expired US 5,870,405): a frame whose two words both needed three corrections is taken as
// wrong and the last good frame repeated; under a running error rate the
// unprotected voicing is overruled for loud harmonics and the frame's summed amplitudes are held to a limit, so a bit
// error is a dip, not a squawk; past 7.5 % the output mutes until the channel recovers.
void dstar_ambe_decode_errs(dstar_ambe_t *codec, const uint8_t bits[DSTAR_AMBE_BITS], int c0, int c1,
	int16_t pcm[MBE_FRAME_LEN]);
void dstar_ambe_encode(dstar_ambe_t *codec, const int16_t pcm[MBE_FRAME_LEN], uint8_t bits[DSTAR_AMBE_BITS]);

#endif
