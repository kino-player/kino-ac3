# kino-ac3

Pure-Crystal ATSC A/52 (AC-3 / E-AC-3 / Dolby Digital / Dolby Digital Plus) audio decoder and AC-3 encoder supporting mono, stereo, and multichannel (up to 5.1) streams with optional stereo downmix.

## Features

- Zero C or FFmpeg runtime dependencies (pure Crystal stdlib)
- Full ATSC A/52 SyncInfo & BSI parser and E-AC-3 (Annex E) support (48 / 44.1 / 32 kHz, 32..640 kbps, `acmod` 0..7 + LFE)
- Complete 6-block audio frame decoding:
  - Channel coupling with coordinates and phase flags
  - E-AC-3 Enhanced Coupling (`ecplinu`), Spectral Extension (SPX), and Adaptive Hybrid Transform (AHT)
  - Stereo rematrixing (`acmod == 2`)
  - D15, D25, and D45 differential exponent decoding
  - Full A/52 §7.2 parametric bit allocation (including delta bit allocation)
  - Grouped symmetric (3/5/7/11/15-level) and asymmetric (5..16-bit) mantissa decoding + LFSR dithering
  - Fast FFT-based 512-point (long) and 256-point (short) IMDCT with Kaiser-Bessel-derived (KBD) windowing and overlap-add
  - Stereo Lo/Ro downmix using `cmixlev`/`surmixlev` or native multichannel output in standard SMPTE/WAV channel order
- Pure-Crystal ATSC A/52 AC-3 encoder (`Kino::AC3::Encoder`, `Kino::AC3::Encoder.open`, `Kino::AC3.encode`):
  - Mono, stereo, and multichannel (1..6 channels, up to 5.1) at 48 / 44.1 / 32 kHz with automatic bitrate snapping (32..640 kbps)
  - 512-point KBD-windowed forward MDCT, adaptive D15/D25/D45/REUSE exponent encoding, shared bit-exact A/52 §7.2 bit allocation, grouped mantissa packing, and exact CRC-16-IBM (`crc1` and `crc2`) generation
- Frame-level (`Kino::AC3::FrameDecoder`, `Kino::AC3::Encoder#encode_frame`), streaming IO (`Kino::AC3::Decoder`, `Kino::AC3::Encoder`), and one-shot (`Kino::AC3.decode`, `Kino::AC3.encode`) APIs
