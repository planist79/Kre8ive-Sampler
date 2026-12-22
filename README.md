# Kre8ive Sampler

**[▶ Launch Interactive Online GUI & Waveform Tester](https://planist79.github.io/Kre8ive-Sampler/)**

A dual-layer creative MPE sampler instrument for Akai MPC standalone hardware (MPC One, One+, Live, Live II, X, Key 37/61, Force, Live III, XL), inspired by **Waves CR8**, built by **planist79** with the Akai MPC Plugin Builder SDK.

## Features
- **2 Sample Layers (A & B)** with Stack, Key Split (C3 / C4), and Velocity Split modes.
- **Bundled Sample Bank (`Content/Samples/`)**: 8 original 16-bit WAV samples (`01_WarmPad.wav` through `08_NoiseSweep.wav`). You can replace these WAV files in `Content/Samples/` with your own mono/stereo WAVs (keeping the filenames).
- **4 Playback Modes per layer**: `Play` (gated ADSR), `Launch` (one-shot), `Loop` (sustain loop), and `Freeze` (CR8-style grain lock at the Start position).
- **3 Playback Engines per layer**: `Classic` (varispeed), `Grain` (windowed overlap-add granular), and `LoFi` (decimated/saturated).
- **Per-Layer Controls**: Sample select, Level, Pan, Coarse Tune (-24..+24 st), Fine Tune (-100..+100 ct), Start/End window, Reverse, Grain Size.
- **Multimode SVF Filter**: LP, BP, HP, and Notch with Cutoff, Resonance, Drive, Key Tracking, Velocity-to-Filter, and Filter Envelope amount.
- **Modulation Station**: Amp ADSR, Mod ADSR, LFO 1 (free or tempo-synced to MPC BPM), LFO 2, and Mod Env matrix assignable to Cutoff, Pitch, Start, Pan, or Level.
- **Full MPE Support**: Per-note pitch bend, Press, and Slide with selectable destinations (`Pitch`, `Cutoff`, `Reso`, `Start`, `Amp`, `Pan`).

## Requirements & Installation
- Requires **MPC OS 3.10.1 or later**.
- Enable **Preferences → Enhancements (Beta) → Enable Enhancements** and **External Plugin Support**.
- Copy `build/planist79 - VST - Kre8ive Sampler/` into `VST2 Plugins/` on your SD card or USB drive.
- Note: Instrument plugins do not run on the MPC Sample.

## CPU Expectations
- 6-voice polyphony with dual layers and 16-sample-stepped SVF updates is tuned to run comfortably on the 32-bit ARM Cortex-A17 (MPC One Gen 1).
