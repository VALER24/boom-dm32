// SPDX-License-Identifier: ISC
// Copyright (c) 2026 lyra XE1POC
// Copyright (c) 2026 Collin Holdsworth K0NNK (DVSI calibration, receive concealment)
// First-generation AMBE fixed-point reconstruction from mbelib's ISC description and tables, corrected to match DVSI's
// AMBE-3000 D-STAR decoder where mbelib differs from it. The corrections are the published measurements of
// arancormonk/mbelib-neo (pull requests 105, 145 and 173, against DVSI's D-STAR test vectors and a DVstick 30),
// reimplemented here: the pitch law and harmonic count (ambe2400_tables.h), the prediction coefficient 0.80, the
// voicing bands' 250 Hz overlap, and pitch codes 125 to 127 played as lost frames. The send and receive levels are
// set from loudness measurements against a DVSI-matched codec (TX_HEADROOM, RX_HEADROOM).
#include "ambe2400.h"

#include <limits.h>
#include <stdbool.h>
#include <string.h>

#include "dsp/fxp.h"
#include "mbe/mbe_dsp.h"
#include "ambe2400_tables.h"

// Model amplitude to PCM, log2 Q11, for the estimator and the synthesis alike (mbelib's x7, log2 7 = 5751, is gone: the
// spectral shape works on the model scale). Levels are set by TX_HEADROOM and RX_HEADROOM below, from measurements
#define VOICE_GAIN 0
// Transmit: the estimator's PCM amplitudes go out 3 dB under the model scale, so loud syllables keep 3 dB before the
// top gain code. Measured with a DVSI-matched decoder (xombe): speech at -30 dBFS comes out at -25 dBFS, as the old
// x7 encoder's did; the level over the air is set by the board's D-STAR preamp (hal_radio_t.dstar_mic_preamp_q8)
#define TX_HEADROOM 1021	// 3 dB, log2 Q11
#define PREDICT 26214   // 0.80 in Q15: the prediction from the last frame that matches DVSI's decodes (mbelib: 0.65)
#define Q11 2048
// Receive: +6 dB on the synthesis (a negative headroom). Measured on four codec2 speech samples encoded by a
// DVSI-matched encoder (an ICOM-like stream): without it the decoder plays 6 dB under DVSI's level (-36 dBFS for
// -30 dBFS speech), with it -29.4 dBFS, the old firmware's -28.7 within a dB, with no clipped sample and the same PESQ
#define RX_HEADROOM (-Q11)

static const uint8_t positions[9][9] = {
	{0,1,2,3,4,5,48},
	{38,39,40,41},
	{6,7,8,9,42,43},
	{10,11,12,13,14,15,16,44,45},
	{17,18,19,20,21,46,47},
	{22,23,25,26},
	{27,28,29,30},
	{31,32,33,34},
	{35,36,37},
};
static const uint8_t widths[9] = { 7, 4, 6, 9, 7, 4, 4, 4, 3 };
static const int16_t (*const hoc[4])[4] = { hoc0, hoc1, hoc2, hoc3 };

static void fields(const uint8_t *bits, uint16_t *b)
{
	for (unsigned i = 0; i < 9; i++) {
		b[i] = 0;
		for (unsigned j = 0; j < widths[i]; j++)
			b[i] = (b[i] << 1) | (bits[positions[i][j]] & 1u);
	}
	b[8] <<= 1; // the least significant bit of the last codebook index is not carried
}

static void pack(uint16_t *b, uint8_t *bits)
{
	memset(bits, 0, DSTAR_AMBE_BITS);
	b[8] >>= 1;
	for (unsigned i = 0; i < 9; i++)
		for (unsigned j = 0; j < widths[i]; j++)
			bits[positions[i][j]] = (b[i] >> (widths[i] - 1u - j)) & 1u;
}

static void transform(const int32_t *in, unsigned n, int32_t *out, unsigned count)
{
	uint32_t step = UINT32_C(0x40000000) / n;
	for (unsigned k = 0; k < count; k++) {
		int32_t sum = 0;
		uint32_t phase = step * k, delta = 2u * phase;
		for (unsigned i = 0; i < n; i++, phase += delta)
			sum += fxp_mul_q15(in[i], (int16_t)mbe_cos_i(phase));
		out[k] = sum / (int32_t)n;
	}
}

static int32_t reconstruct(const int32_t *c, unsigned count, unsigned at, unsigned n)
{
	int32_t sum = c[0];
	uint32_t step = (UINT32_C(0x40000000) / n) * (2u * at + 1u);
	uint32_t phase = step;
	for (unsigned k = 1; k < count; k++, phase += step)
		sum += fxp_mul_q15(2 * c[k], (int16_t)mbe_cos_i(phase));
	return sum;
}

// Harmonic l + 1 voiced under the voicing code: b1's bits 3..0 are the 1 kHz bands from 0 Hz up, and a voiced band
// also covers the 250 Hz just below it (DVSI's decoder, measured: a harmonic is voiced when its band's bit or the bit
// of the band 250 Hz above it is set). voicing[][] holds the bits per 500 Hz column (mbelib's AmbePlusVuv)
static unsigned khz_band(uint32_t hz)
{
	return hz < 3000u ? hz / 1000u : 3u;
}

static bool voiced(unsigned b1, uint32_t pitch, unsigned l)
{
	uint32_t hz = (uint32_t)(((uint64_t)pitch * 8000u * (l + 1u)) >> 32);
	return voicing[b1][2u * khz_band(hz)] || voicing[b1][2u * khz_band(hz + 250u)];
}

// Resample the last frame's log magnitudes and remove their mean.
static void predict(const dstar_ambe_history_t *h, unsigned n, int32_t *out)
{
	int32_t sum = 0;
	unsigned rem = 0, old = 0;
	for (unsigned i = 0; i < n; i++) {
		rem += h->l;
		while (rem >= n) {
			rem -= n;
			old++;
		}
		if (h->l == 0) {
			out[i] = 0;
		} else {
			int32_t p = h->logm[old == 0 ? 0 : old - 1];
			int32_t q = h->logm[old >= h->l ? h->l - 1u : old];
			out[i] = ((p + (q - p) * (int32_t)rem / (int32_t)n) * PREDICT) >> 15;
		}
		sum += out[i];
	}
	int32_t avg = sum / (int32_t)n;
	for (unsigned i = 0; i < n; i++)
		out[i] -= avg;
}

static void prba(const uint16_t *b, int32_t out[8])
{
	int32_t g[8] = {0};
	for (unsigned i = 0; i < 3; i++)
		g[i + 1] = prba24[b[3]][i];
	for (unsigned i = 0; i < 4; i++)
		g[i + 4] = prba58[b[4]][i];
	for (unsigned i = 0; i < 8; i++)
		out[i] = reconstruct(g, 8, i, 8);
}

static void dequantize(dstar_ambe_history_t *h, const uint16_t *b, mbe_params_t *p, int32_t *shape)
{
	int32_t low[8];
	unsigned bi = b[0], n = lengths[bi], at = 0;
	int32_t avg = 0;
	int32_t coeff[6];

	predict(h, n, shape);
	prba(b, low);
	for (unsigned block = 0; block < 4; block++) {
		unsigned count = blocks[n][block];
		unsigned need = count < 6 ? count : 6;
		unsigned pair = block * 2;
		coeff[0] = (low[pair] + low[pair + 1]) / 2;
		coeff[1] = ((low[pair] - low[pair + 1]) * 11585) >> 15; // 1 / (2 sqrt(2))
		for (unsigned k = 2; k < need; k++)
			coeff[k] = hoc[block][b[5 + block]][k - 2];
		for (unsigned i = 0; i < count; i++, at++) {
			shape[at] += reconstruct(coeff, need, i, count);
			avg += shape[at];
		}
	}

	int32_t gamma = gain[b[2]] + h->gamma / 2;
	int32_t offset = gamma - mbe_log2_q11(n) / 2 - avg / (int32_t)n;
	h->l = n;
	h->gamma = fxp_sat16(gamma);
	p->L = n;
	p->w0 = w0[bi];
	p->flags = 0;
	for (unsigned i = 0; i < n; i++) {
		int32_t model = shape[i] + offset;
		h->logm[i] = fxp_sat16(model);
		p->v[i] = voiced(b[1], p->w0, i);
		p->a[i] = fxp_sat16(model + VOICE_GAIN + (p->v[i] ? 0 : noise_gain[bi]));
	}
}

int dstar_ambe_unpack(dstar_ambe_history_t *h, const uint8_t bits[DSTAR_AMBE_BITS], mbe_params_t *p)
{
	uint16_t b[9];
	int32_t shape[MBE_MAXL];
	fields(bits, b);
	if (b[0] >= 120) {
		// DVSI's decoder plays 125 to 127 as lost frames (mbelib took 126 and 127 for tones)
		if (b[0] >= 125)
			return DSTAR_VOICE_BAD;
		memset(p, 0, sizeof(*p));
		memset(h, 0, sizeof(*h));
		return DSTAR_VOICE_SILENCE;
	}
	dequantize(h, b, p, shape);
	return DSTAR_VOICE_OK;
}

static mbe_mem_t synth_mem(dstar_ambe_t *c)
{
	return (mbe_mem_t){ &c->synth, &c->previous, &c->current, c->scratch };
}

#define ER_STEP		17848		// a corrected bit: 0.05 / 47 protected bits, Q24 (the rate keeps 0.95 of itself)
#define ER_CLEAN	83886		// 0.005: at or under this, with a clean frame, nothing is smoothed
#define ER_SOME		209715		// 0.0125
#define ER_MUTE		1258291		// 0.075 of the protected bits wrong: mute (random bits read about 0.105)
#define AMP_SHRINK	900		// the amplitude limit's fall per corrected bit
#define ENERGY_MIN	10000u
#define ENERGY_INIT	75000u
#define AMP_MAX_CLEAN	20480

void dstar_ambe_reset(dstar_ambe_t *c)
{
	c->err_rate = 0;
	c->energy = ENERGY_INIT;
	c->amp_max = AMP_MAX_CLEAN;
	memset(&c->history, 0, sizeof(c->history));
	mbe_est_init(&c->estimate);
	mbe_mem_t m = synth_mem(c);
	mbe_synth_init(&m);
}

void dstar_ambe_decode(dstar_ambe_t *c, const uint8_t bits[DSTAR_AMBE_BITS], int16_t pcm[MBE_FRAME_LEN])
{
	mbe_mem_t m = synth_mem(c);
	int status = bits ? dstar_ambe_unpack(&c->history, bits, &c->params) : DSTAR_VOICE_BAD;
	if (status == DSTAR_VOICE_OK)
		for (int i = 0; i < c->params.L; i++)
			c->params.a[i] = fxp_sat16((int32_t)c->params.a[i] - RX_HEADROOM);
	int repeat = mbe_synth_frame(&m, &c->params, status == DSTAR_VOICE_BAD, pcm);
	if (repeat > MBE_REPEAT_MAX)
		memset(&c->history, 0, sizeof(c->history));
}

// Smoothing under errors, on the model amplitudes (h->logm, log2 Q11) of the frame just unpacked into p: the energy
// is followed on every frame, the rest only when the channel or this frame had errors. Then the amplitudes the
// synthesis takes are rebuilt from the model with the voicing it ends with. Returns whether anything changed.
static bool smooth(dstar_ambe_t *c, unsigned pitch, int total)
{
	mbe_params_t *p = &c->params;
	const int16_t *model = c->history.logm;
	int L = p->L;
	uint32_t r0 = 0, am = 0;
	bool changed = false;

	for (int l = 0; l < L; l++)
		r0 += (uint32_t)mbe_exp2_q11(fxp_clamp(2 * model[l], -32768, 26 * Q11));
	c->energy = c->energy - c->energy / 20 + r0 / 20;
	if (c->energy < ENERGY_MIN)
		c->energy = ENERGY_MIN;
	if (c->err_rate <= ER_CLEAN && total == 0)
		return false;

	int32_t lg = 0;
	// voicing (four unprotected bits): a harmonic louder than V = 45.255 E^0.375 / exp(277.26 rate), or 1.414 E^0.375
	// on a poor channel, is taken as voiced whatever its bit says
	{
		int32_t lv = (3 * mbe_log2_q11(c->energy)) >> 3;

		lv += c->err_rate <= ER_SOME ? 11264 - (int32_t)((400u * c->err_rate) >> 13) : 1024;
		for (int l = 0; l < L; l++)
			if (model[l] > lv && !p->v[l]) {
				p->v[l] = 1;
				changed = true;
			}
	}
	// amplitudes: their sum is held to a limit that is 20480 on a clean channel and shrinks while errors keep coming
	if (c->err_rate <= ER_CLEAN && total <= 2)
		c->amp_max = AMP_MAX_CLEAN;
	else
		c->amp_max = (int32_t)fxp_clamp(c->amp_max + 6000 - AMP_SHRINK * total, 1, 1 << 26);
	for (int l = 0; l < L; l++)
		am += (uint32_t)mbe_exp2_q11(fxp_clamp(model[l] + 4 * Q11, -32768, 24 * Q11));	// Q4
	if (((uint32_t)c->amp_max << 4) <= am) {
		lg = mbe_log2_q11((uint32_t)c->amp_max << 4) - mbe_log2_q11(am);
		changed = true;
	}
	if (changed)
		for (int l = 0; l < L; l++)
			p->a[l] = fxp_sat16(model[l] + lg + VOICE_GAIN + (p->v[l] ? 0 : noise_gain[pitch]) - RX_HEADROOM);
	return changed;
}

void dstar_ambe_decode_errs(dstar_ambe_t *c, const uint8_t bits[DSTAR_AMBE_BITS], int c0, int c1,
	int16_t pcm[MBE_FRAME_LEN])
{
	mbe_mem_t m = synth_mem(c);
	int total = bits ? c0 + c1 : 0;
	int status = DSTAR_VOICE_BAD;

	if (bits) {
		c->err_rate = c->err_rate - c->err_rate / 20 + ER_STEP * (uint32_t)total;
		// both words at the most their codes correct: most likely a wrong correction, not the frame sent. Tuned
		// against PESQ on random and fading (Gilbert-Elliott) channels: a looser rule costs more on random errors
		// than it saves in fades
		if (!(c0 >= 3 && total >= 6))
			status = dstar_ambe_unpack(&c->history, bits, &c->params);
	} else {
		// lost or uncorrectable: the channel is worse than any count says
		c->err_rate = c->err_rate - c->err_rate / 20 + ER_STEP * 4u;
	}
	if (status == DSTAR_VOICE_SILENCE || c->err_rate > ER_MUTE) {
		bool mute = status != DSTAR_VOICE_SILENCE;
		memset(&c->params, 0, sizeof c->params);
		memset(&c->history, 0, sizeof c->history);
		mbe_synth_frame(&m, &c->params, 0, pcm);
		if (mute)
			c->amp_max = AMP_MAX_CLEAN;
		return;
	}
	if (status == DSTAR_VOICE_OK) {
		unsigned pitch = (unsigned)(bits[0] << 6 | bits[1] << 5 | bits[2] << 4 | bits[3] << 3 | bits[4] << 2 |
					    bits[5] << 1 | bits[48]);
		for (int i = 0; i < c->params.L; i++)
			c->params.a[i] = fxp_sat16((int32_t)c->params.a[i] - RX_HEADROOM);
		smooth(c, pitch < 120 ? pitch : 119, total);
	}
	int repeat = mbe_synth_frame(&m, &c->params, status == DSTAR_VOICE_BAD, pcm);
	if (repeat > MBE_REPEAT_MAX)
		memset(&c->history, 0, sizeof(c->history));
}

static unsigned nearest(const int32_t *want, const int16_t *table, unsigned entries,
			unsigned stride, unsigned used, unsigned step)
{
	uint32_t best = UINT32_MAX;
	unsigned index = 0;
	for (unsigned i = 0; i < entries; i += step) {
		uint32_t cost = 0;
		for (unsigned j = 0; j < used; j++) {
			int32_t d = (want[j] - table[i * stride + j]) >> 3;
			cost += (uint32_t)(d * d);
		}
		if (cost < best) {
			best = cost;
			index = i;
		}
	}
	return index;
}

static unsigned pitch_code(int target)
{
	unsigned lo = 0, hi = 119;
	while (lo < hi) {
		unsigned mid = (lo + hi) / 2;
		if (period4[mid] < target)
			lo = mid + 1;
		else
			hi = mid;
	}
	return lo > 0 && target - period4[lo - 1] <= (int)period4[lo] - target ? lo - 1 : lo;
}

void dstar_ambe_encode(dstar_ambe_t *c, const int16_t pcm[MBE_FRAME_LEN], uint8_t bits[DSTAR_AMBE_BITS])
{
	uint16_t b[9] = {0};
	int32_t residual[MBE_MAXL], r[8], g[8], dct[6];
	mbe_params_t *p = &c->params;
	mbe_est_t e;
	mbe_est_frame(&c->estimate, pcm, c->scratch, &e);
	if (e.zero) {
		b[0] = 124;
		pack(b, bits);
		memset(&c->history, 0, sizeof(c->history));
		return;
	}

	bool pitched = e.period4 != 0 && e.periodic >= -2700;
	b[0] = pitched ? pitch_code(e.period4) : 80;
	if (pitched && e.period4 >= 144) {
		unsigned octave = pitch_code(e.period4 / 2);
		if (mbe_est_mismatch(c->scratch, w0[octave]) + 500 < mbe_est_mismatch(c->scratch, w0[b[0]]))
			b[0] = octave;
	}
	unsigned n = lengths[b[0]];
	p->L = n;
	p->w0 = w0[b[0]];
	unsigned harmonics_per_band = (UINT32_C(0x20000000) + p->w0 / 2u) / p->w0;
	// An unpitched frame transmits all four bands as noise. Estimate its
	// amplitudes with the same noise model the receiver will synthesize.
	if (!pitched)
		e.period4 = 0;
	mbe_est_params(&c->estimate, c->scratch, &e, p, harmonics_per_band, 4);
	if (pitched) {
		unsigned best = UINT_MAX;
		for (unsigned v = 0; v < 16; v++) {
			unsigned miss = 0;
			for (unsigned i = 0; i < n; i++)
				miss += (p->v[i] != voiced(v, p->w0, i)) * (i < n / 2 ? 2u : 1u);
			if (miss < best) {
				best = miss;
				b[1] = v;
			}
		}
	}

	predict(&c->history, n, residual);
	int32_t sum = 0;
	for (unsigned i = 0; i < n; i++) {
		// The estimator's amplitudes are PCM amplitudes: DVSI's model scale as it is (VOICE_GAIN 0). The old
		// "presence" lift above 1.5 kHz made up for the harmonic count mbelib had wrong; with DVSI's count the
		// envelope reaches the far end where it belongs and needs no lift
		int32_t a = p->a[i] == MBE_A_SILENT ? -8 * Q11 : p->a[i] - VOICE_GAIN - TX_HEADROOM;
		if (!voiced(b[1], p->w0, i))
			a -= noise_gain[b[0]];
		residual[i] = fxp_clamp(a, -8 * Q11, 14 * Q11) - residual[i];
		sum += residual[i];
	}
	int32_t mean = sum / (int32_t)n;
	int32_t delta = mean + mbe_log2_q11(n) / 2 - c->history.gamma / 2;
	b[2] = nearest(&delta, gain, 64, 1, 1, 1);
	for (unsigned i = 0; i < n; i++)
		residual[i] -= mean;

	unsigned at = 0;
	for (unsigned block = 0; block < 4; block++) {
		unsigned count = blocks[n][block], need = count < 6 ? count : 6;
		transform(&residual[at], count, dct, need);
		r[block * 2] = dct[0] + fxp_mulshr(dct[1], 46341, 15);
		r[block * 2 + 1] = dct[0] - fxp_mulshr(dct[1], 46341, 15);
		b[5 + block] = nearest(dct + 2, hoc[block][0], 16, 4, need > 2 ? need - 2 : 0, block == 3 ? 2 : 1);
		at += count;
	}
	transform(r, 8, g, 8);
	b[3] = nearest(g + 1, prba24[0], 512, 3, 3, 1);
	b[4] = nearest(g + 4, prba58[0], 128, 4, 4, 1);
	dequantize(&c->history, b, p, residual);
	pack(b, bits);
}
