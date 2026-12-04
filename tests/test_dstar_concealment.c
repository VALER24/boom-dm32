// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 lyra XE1POC
// Copyright (c) 2026 Collin Holdsworth K0NNK
// D-STAR receive concealment (dstar_ambe_decode_errs): on a clean channel it is the plain decoder, sample for sample;
// on a fading channel its output is never louder than the clean decode by more than a margin (no squawks), and it
// mutes a channel that has gone to noise.
#include "ambe_wire.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static dstar_ambe_t tx, rx_plain, rx_errs, rx_clean, rx_fade;

static uint32_t lcg = 12345;
static unsigned rnd(void)
{
	lcg = lcg * 1664525u + 1013904223u;
	return lcg >> 8;
}

// A voiced test talker: a 140 Hz glottal-like pulse train through two formant resonators, syllables of 300 ms
static void talker(unsigned frame, int16_t pcm[MBE_FRAME_LEN])
{
	static int32_t y1a, y2a, y1b, y2b;
	for (unsigned n = 0; n < MBE_FRAME_LEN; n++) {
		unsigned t = frame * MBE_FRAME_LEN + n;
		int32_t x = (t % 57u) == 0 ? 9000 : 0;
		int32_t ya = x + ((y1a * 3080) >> 11) - ((y2a * 1966) >> 11);	// about 700 Hz
		y2a = y1a;
		y1a = ya;
		int32_t yb = (ya >> 2) + ((y1b * 1180) >> 11) - ((y2b * 1700) >> 11);	// about 1.9 kHz
		y2b = y1b;
		y1b = yb;
		int32_t v = (ya + yb) >> 2;
		if ((t / 2400u) % 2u)
			v /= 8;	// a quieter syllable
		pcm[n] = (int16_t)(v > 32767 ? 32767 : v < -32768 ? -32768 : v);
	}
}

static uint64_t energy(const int16_t *p)
{
	uint64_t e = 0;
	for (unsigned i = 0; i < MBE_FRAME_LEN; i++)
		e += (uint64_t)((int32_t)p[i] * p[i]);
	return e;
}

int main(void)
{
	int16_t pcm[MBE_FRAME_LEN], a[MBE_FRAME_LEN], b[MBE_FRAME_LEN];
	uint8_t bits[DSTAR_AMBE_BITS], raw[DSTAR_AMBE_BITS], frame[DSTAR_VOICE_BYTES], hit[DSTAR_VOICE_BYTES];
	unsigned checks = 0;

	dstar_ambe_reset(&tx);
	dstar_ambe_reset(&rx_plain);
	dstar_ambe_reset(&rx_errs);
	dstar_ambe_reset(&rx_clean);
	dstar_ambe_reset(&rx_fade);

	// clean: identical output, and the wire decode reports no corrections
	for (unsigned f = 0; f < 300; f++) {
		int c0 = -1, c1 = -1;
		talker(f, pcm);
		dstar_ambe_encode(&tx, pcm, bits);
		dstar_ambe_wire_encode(bits, frame);
		assert(dstar_ambe_wire_decode_errs(frame, raw, &c0, &c1));
		assert(c0 == 0 && c1 == 0);
		assert(memcmp(raw, bits, sizeof raw) == 0);
		dstar_ambe_decode(&rx_plain, raw, a);
		dstar_ambe_decode_errs(&rx_errs, raw, c0, c1, b);
		assert(memcmp(a, b, sizeof a) == 0);
		checks += 4;
	}

	// counts: one flipped bit in each Golay word is reported and corrected
	{
		int c0, c1;
		memcpy(hit, frame, sizeof hit);
		hit[0] ^= 0x80;	// position 0: the first word
		hit[0] ^= 0x20;	// position 2: the second word
		assert(dstar_ambe_wire_decode_errs(hit, raw, &c0, &c1));
		assert(c0 == 1 && c1 == 1);
		checks++;
	}

	// fading: a Gilbert-Elliott channel, 12 % bit errors in its bad state. No frame may come out more than 6 dB above
	// the loudest clean decode
	dstar_ambe_reset(&tx);
	uint64_t clean_max = 0, fade_max = 0;
	int bad = 0;
	for (unsigned f = 0; f < 600; f++) {
		int c0, c1;
		talker(f, pcm);
		dstar_ambe_encode(&tx, pcm, bits);
		dstar_ambe_wire_encode(bits, frame);
		dstar_ambe_decode(&rx_clean, bits, a);
		uint64_t e = energy(a);
		if (e > clean_max)
			clean_max = e;
		memcpy(hit, frame, sizeof hit);
		for (unsigned k = 0; k < 72; k++) {
			if (bad ? rnd() % 1000 < 30 : rnd() % 1000 < 4)
				bad = !bad;
			if (rnd() % 1000 < (bad ? 120u : 2u))
				hit[k / 8] ^= (uint8_t)(0x80u >> (k % 8));
		}
		bool ok = dstar_ambe_wire_decode_errs(hit, raw, &c0, &c1);
		dstar_ambe_decode_errs(&rx_fade, ok ? raw : NULL, c0, c1, b);
		e = energy(b);
		if (e > fade_max)
			fade_max = e;
	}
	assert(fade_max <= clean_max * 4);
	checks++;

	// noise: a channel of random bits mutes within a second
	{
		uint64_t tail = 0;
		for (unsigned f = 0; f < 100; f++) {
			int c0, c1;
			for (unsigned k = 0; k < DSTAR_VOICE_BYTES; k++)
				hit[k] = (uint8_t)rnd();
			bool ok = dstar_ambe_wire_decode_errs(hit, raw, &c0, &c1);
			dstar_ambe_decode_errs(&rx_fade, ok ? raw : NULL, c0, c1, b);
			if (f >= 50)
				tail += energy(b);
		}
		assert(tail == 0);
		checks++;
	}
	printf("test_dstar_concealment: %u checks, PASSED\n", checks);
	return 0;
}
