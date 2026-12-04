<!-- SPDX-License-Identifier: MIT -->
# xombe (vendored)

The D-STAR (AMBE 2400) receive decoder of [xombe](https://github.com/x0rro/xombe) 0.1.0, commit `2f0a8e7`,
copyright (c) 2026 x0rro, MIT license (`LICENSE` here). Unmodified sources; the encoder (`src/enc`) is left out and
`include/xombe_config.h` is this build's configuration (decoder only, D-STAR on, q15 fixed-point kernels) in place
of the CMake-generated one.

The firmware compiles only the decoder's files (the `XO_SRC` list in the firmware Makefile patch,
`integration/current/k0nnk-dstar-xombe.patch`), so the AMBE+2 encoder, the transcoders and the closed-loop quantizer
tables cost no flash. `core/dstar/radio_dstar.c` decodes each received voice frame with it and falls back to the
built-in fixed-point decoder (`core/dstar/ambe2400.c`) on its own if a frame takes longer than the radio can give it.

Transmit stays on the built-in encoder: xombe's encoder needs about 61 KB of RAM and floating-point work this
soft-float core can't do in real time.

Patent note (from upstream): patents covering methods used in this code may still be in force in some
jurisdictions.
