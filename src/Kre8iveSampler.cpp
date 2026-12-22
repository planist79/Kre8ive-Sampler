// Kre8ive Sampler - Creative Multi-Layer MPE Sampler for Akai MPC
// By planist79
//
// Signal flow:
//   MIDI (Note On/Off, MPE per-note Bend / Press / Slide, ModWheel, Sustain)
//     -> VoiceAllocator<6> (per-note channel tracking)
//     -> Per-voice dual sample layers (Layer A + Layer B):
//          * Stack / Key-Split (C3, C4) / Velocity-Split routing
//          * Classic (varispeed), Grain (windowed grain / Freeze), LoFi (decimated)
//          * Play (gated), Launch (one-shot), Loop (sustain loop), Freeze (grain lock)
//          * Reverse, Start/End window, Tune/Fine, Pan, Level
//     -> Per-voice Stereo Cytomic SVF (LP / BP / HP / Notch) + Drive
//     -> Per-voice Amp ADSR + Mod ADSR
//     -> Global LFO 1 (free or tempo-synced) + LFO 2 + Mod Env matrix
//     -> Stereo Width + Master Volume (smoothed)

#include "mpc_plugin.h"
#include "dsp/adsr.h"
#include "dsp/lfo.h"
#include "dsp/math.h"
#include "dsp/mpe.h"
#include "dsp/smoother.h"
#include "dsp/svf.h"
#include "dsp/tempo.h"
#include "dsp/voice.h"
#include "dsp/wav.h"

#include <cmath>
#include <vector>

namespace {

enum ParamIndex
{
    kVolume = 0,     // Master output gain (dB) - Param 0 is nudged on load
    kWidth,          // Stereo width (0..200 %)
    kLayerMode,      // Stack / Split C3 / Split C4 / Vel Split
    kGlide,          // Pitch glide time (0..500 ms)

    // Layer A
    kASample,        // Sample slot 0..7
    kALevel,         // Layer A level (0..100 %)
    kAPan,           // Layer A pan (-100..100 %)
    kATune,          // Layer A coarse tune (-24..24 st)
    kAFine,          // Layer A fine tune (-100..100 ct)
    kAStart,         // Sample start (0..95 %)
    kAEnd,           // Sample end (5..100 %)
    kAMode,          // Play / Launch / Loop / Freeze
    kAReverse,       // Reverse playback (Off / On)
    kAEngine,        // Classic / Grain / LoFi
    kAGrainSz,       // Grain size for Grain/Freeze (15..250 ms)

    // Layer B
    kBSample,        // Sample slot 0..7
    kBLevel,         // Layer B level (0..100 %)
    kBPan,           // Layer B pan (-100..100 %)
    kBTune,          // Layer B coarse tune (-24..24 st)
    kBFine,          // Layer B fine tune (-100..100 ct)
    kBStart,         // Sample start (0..95 %)
    kBEnd,           // Sample end (5..100 %)
    kBMode,          // Play / Launch / Loop / Freeze
    kBReverse,       // Reverse playback (Off / On)
    kBEngine,        // Classic / Grain / LoFi
    kBGrainSz,       // Grain size for Grain/Freeze (15..250 ms)

    // Filter
    kFiltMode,       // LP / BP / HP / Notch
    kCutoff,         // Filter cutoff (40..18000 Hz)
    kReso,           // Filter resonance (0..95 %)
    kDrive,          // Filter saturation drive (0..100 %)
    kFiltEnv,        // ModEnv -> Filter Cutoff (-100..100 %)
    kKeyTrack,       // Keyboard tracking -> Cutoff (0..100 %)
    kVelFilt,        // Velocity -> Cutoff (0..100 %)

    // Envelopes
    kAmpAttack,
    kAmpDecay,
    kAmpSustain,
    kAmpRelease,
    kModAttack,
    kModDecay,
    kModSustain,
    kModRelease,

    // Modulation Station
    kLfo1Shape,
    kLfo1Sync,
    kLfo1Rate,
    kLfo1Div,
    kLfo1Dest,       // Cutoff / Pitch / Start / Pan / Level
    kLfo1Amt,        // -100..100 %
    kLfo2Shape,
    kLfo2Rate,
    kLfo2Dest,       // Cutoff / Pitch / Start / Pan / Level
    kLfo2Amt,        // -100..100 %
    kModEnvDest,     // Cutoff / Pitch / Start / Pan / Level
    kModEnvAmt,      // -100..100 %
    kVelAmp,         // Velocity -> Amp (0..100 %)

    kZeroSnap,       // Automatic zero-crossing snap (Off / On)
    kALoopType,      // Forward / Fwd-Rev
    kBLoopType,      // Forward / Fwd-Rev

    kNumParams
};

constexpr int kNumVoices = 6;
constexpr int kNumSamples = 8;

static const char* kSampleFiles[kNumSamples] = {
    "Samples/01_WarmPad.wav",
    "Samples/02_AnalogBass.wav",
    "Samples/03_ElectricKeys.wav",
    "Samples/04_PluckHarp.wav",
    "Samples/05_VocalChoir.wav",
    "Samples/06_GlitchPerc.wav",
    "Samples/07_TapeOrgan.wav",
    "Samples/08_NoiseSweep.wav"
};

static const float kSampleRootNotes[kNumSamples] = {
    48.0f, // C3
    36.0f, // C2
    60.0f, // C4
    60.0f, // C4
    48.0f, // C3
    60.0f, // C4 (perc loop)
    48.0f, // C3
    60.0f  // C4 (noise)
};

struct SampleBank
{
    struct Entry
    {
        std::vector<float> data;
        double sampleRate = 44100.0;
        float rootNote = 60.0f;
    };

    Entry entries[kNumSamples];

    void loadAll()
    {
        for (int i = 0; i < kNumSamples; ++i)
        {
            entries[i].rootNote = kSampleRootNotes[i];
            dsp::WavData wav;
            if (dsp::loadWav(mpc::contentPath(kSampleFiles[i]), wav) && wav.numFrames() > 0)
            {
                entries[i].sampleRate = wav.sampleRate;
                entries[i].data = std::move(wav.channels[0]);
            }
            else
            {
                // Fallback synthesized waveform if WAV is missing
                const int n = 44100;
                entries[i].sampleRate = 44100.0;
                entries[i].data.resize(n);
                const float f0 = mpc::noteToHz(kSampleRootNotes[i]);
                for (int s = 0; s < n; ++s)
                {
                    float t = (float)s / 44100.0f;
                    entries[i].data[s] = 0.5f * std::sin(mpc::dsp::kTwoPi * f0 * t);
                }
            }
        }
    }
};

struct LayerReader
{
    double pos = 0.0;
    int dir = 1;
    float grainPhase = 0.0f;
    float lofiHold = 0.0f;
    int lofiCounter = 0;
    bool finished = false;

    void reset(double startPos, bool reverse)
    {
        pos = startPos;
        dir = reverse ? -1 : 1;
        grainPhase = 0.0f;
        lofiHold = 0.0f;
        lofiCounter = 0;
        finished = false;
    }

    static double snapZeroCrossing(const std::vector<float>& buf, double targetIdx, int radius = 512)
    {
        const int n = (int)buf.size();
        if (n < 4) return mpc::clamp(targetIdx, 0.0, (double)std::max(0, n - 1));
        int center = mpc::clamp((int)std::llround(targetIdx), 0, n - 2);
        if (std::fabs(buf[center]) < 1.0e-4f) return (double)center;
        for (int r = 0; r <= radius; ++r)
        {
            int hi = center + r;
            if (hi + 1 < n && ((buf[hi] <= 0.0f && buf[hi + 1] > 0.0f) || (buf[hi] >= 0.0f && buf[hi + 1] < 0.0f)))
                return (double)hi;
            int lo = center - r;
            if (lo >= 0 && lo + 1 < n && ((buf[lo] <= 0.0f && buf[lo + 1] > 0.0f) || (buf[lo] >= 0.0f && buf[lo + 1] < 0.0f)))
                return (double)lo;
        }
        return (double)center;
    }

    static inline float readLinear(const std::vector<float>& buf, double p)
    {
        const int n = (int)buf.size();
        if (n <= 1) return n == 1 ? buf[0] : 0.0f;
        if (p < 0.0) p = 0.0;
        int i0 = (int)p;
        if (i0 >= n - 1) return buf[n - 1];
        float frac = (float)(p - (double)i0);
        return buf[i0] + frac * (buf[i0 + 1] - buf[i0]);
    }

    static inline float hann(float phase01)
    {
        return 0.5f * (1.0f - std::cos(mpc::dsp::kTwoPi * phase01));
    }

    // PlayMode: 0=Play, 1=Launch, 2=Loop, 3=Freeze
    // Engine:   0=Classic, 1=Grain, 2=LoFi
    // LoopType: 0=Forward, 1=Fwd-Rev (ping-pong)
    float render(const SampleBank::Entry& smp, float hostSr, float pitchSemis,
                 float startNorm, float endNorm, int playMode, bool reverse,
                 int engine, float grainMs, bool zeroSnap, int loopType)
    {
        const int total = (int)smp.data.size();
        if (total < 4 || finished) return 0.0f;

        float sN = mpc::clamp(startNorm, 0.0f, 0.95f);
        float eN = mpc::clamp(endNorm, sN + 0.02f, 1.0f);
        double winStart = (double)sN * (double)(total - 1);
        double winEnd   = (double)eN * (double)(total - 1);
        if (zeroSnap)
        {
            winStart = snapZeroCrossing(smp.data, winStart);
            winEnd   = snapZeroCrossing(smp.data, winEnd);
            if (winEnd <= winStart + 4.0) winEnd = std::min((double)(total - 1), winStart + 4.0);
        }
        const double winLen = winEnd - winStart;
        if (winLen < 4.0) return 0.0f;

        const double rateRatio = (smp.sampleRate / (double)hostSr) * (double)mpc::dsp::semitonesToRatio(pitchSemis);

        float out = 0.0f;
        if (playMode == 3 || engine == 1)
        {
            // Lightweight 2-grain Hann-windowed overlap-add for Freeze / Grain mode
            const float grainSamps = mpc::clamp(grainMs * 0.001f * hostSr, 256.0f, 16384.0f);
            const float gInc = 1.0f / grainSamps;
            const double anchor = (playMode == 3) ? winStart : pos;

            float p1 = grainPhase;
            float p2 = grainPhase + 0.5f;
            if (p2 >= 1.0f) p2 -= 1.0f;

            double idx1 = anchor + (double)(p1 * grainSamps) * rateRatio * (reverse ? -1.0 : 1.0);
            double idx2 = anchor + (double)(p2 * grainSamps) * rateRatio * (reverse ? -1.0 : 1.0);

            auto wrapIdx = [&](double x) -> double {
                while (x < winStart) x += winLen;
                while (x >= winEnd) x -= winLen;
                return x;
            };

            out = readLinear(smp.data, wrapIdx(idx1)) * hann(p1)
                + readLinear(smp.data, wrapIdx(idx2)) * hann(p2);

            grainPhase += gInc;
            if (grainPhase >= 1.0f) grainPhase -= 1.0f;

            if (playMode != 3)
            {
                const double adv = (smp.sampleRate / (double)hostSr) * (reverse ? -1.0 : 1.0);
                pos += adv;
                if (pos >= winEnd) pos = (playMode == 2) ? winStart : winEnd;
                if (pos < winStart) pos = (playMode == 2) ? winEnd - 1.0 : winStart;
                if (playMode != 2 && ((reverse && pos <= winStart) || (!reverse && pos >= winEnd)))
                    finished = true;
            }
        }
        else
        {
            out = readLinear(smp.data, pos);
            if (engine == 2)
            {
                // LoFi: subtle 4x sample-and-hold decimation + soft saturation
                if ((lofiCounter++ & 3) == 0) lofiHold = mpc::dsp::fastTanh(out * 1.4f);
                out = lofiHold;
            }

            const double step = rateRatio * (double)(playMode == 2 && loopType == 1 ? dir : (reverse ? -1 : 1));
            pos += step;
            if (pos >= winEnd)
            {
                if (playMode == 2)
                {
                    if (loopType == 1) { pos = winEnd - std::fmod(pos - winEnd, winLen); dir = -1; }
                    else               { pos = winStart + std::fmod(pos - winStart, winLen); }
                }
                else { pos = winEnd; finished = true; }
            }
            else if (pos < winStart)
            {
                if (playMode == 2)
                {
                    if (loopType == 1) { pos = winStart + std::fmod(winStart - pos, winLen); dir = 1; }
                    else               { pos = winEnd - 1.0 - std::fmod(winStart - pos, winLen); }
                }
                else { pos = winStart; finished = true; }
            }
        }
        return out;
    }
};

struct Voice
{
    int note = 60;
    float velocity = 1.0f;
    float currentNote = 60.0f;
    float targetNote = 60.0f;
    bool playA = true;
    bool playB = true;

    LayerReader readerA, readerB;
    mpc::dsp::ADSR ampEnv, modEnv;
    mpc::dsp::SVF svfL, svfR;
    mpc::dsp::Smoother pressSmooth, slideSmooth;

    void setSampleRate(double sr)
    {
        ampEnv.setSampleRate(sr);
        modEnv.setSampleRate(sr);
        svfL.setSampleRate(sr);
        svfR.setSampleRate(sr);
        pressSmooth.setTime(12.0f, sr);
        slideSmooth.setTime(12.0f, sr);
    }

    void reset()
    {
        ampEnv.reset();
        modEnv.reset();
        svfL.reset();
        svfR.reset();
        pressSmooth.snap(0.0f);
        slideSmooth.snap(mpc::dsp::MpeInput::kSlideNeutral);
    }
};

} // namespace

class Kre8iveSampler : public mpc::Plugin
{
public:
    Kre8iveSampler() : mpc::Plugin(makeInfo())
    {
        std::vector<std::string> sampleNames = {
            "Warm Pad", "Analog Bass", "Elec Keys", "Pluck Harp",
            "Vocal Choir", "Glitch Perc", "Tape Organ", "Noise Sweep"
        };
        std::vector<std::string> playModes = {"Play", "Launch", "Loop", "Freeze"};
        std::vector<std::string> engines   = {"Classic", "Grain", "LoFi"};
        std::vector<std::string> dests     = {"Cutoff", "Pitch", "Start", "Pan", "Level"};

        // Master
        addParam(mpc::floatParam ("vol",        "Volume",      -40.0f, 6.0f, -6.0f, "dB", 1));
        addParam(mpc::floatParam ("width",      "Width",       0.0f, 200.0f, 100.0f, "%", 0));
        addParam(mpc::choiceParam("layer_mode", "Layer Mode",  {"Stack", "Split C3", "Split C4", "Vel Split"}, 0));
        addParam(mpc::floatParam ("glide",      "Glide",       0.0f, 500.0f, 0.0f, "ms", 0));

        // Layer A
        addParam(mpc::choiceParam("a_sample",   "A Sample",    sampleNames, 0));
        addParam(mpc::floatParam ("a_level",    "A Level",     0.0f, 100.0f, 85.0f, "%", 0));
        addParam(mpc::floatParam ("a_pan",      "A Pan",       -100.0f, 100.0f, 0.0f, "%", 0));
        addParam(mpc::intParam   ("a_tune",     "A Tune",      -24, 24, 0, "st"));
        addParam(mpc::intParam   ("a_fine",     "A Fine",      -100, 100, 0, "ct"));
        addParam(mpc::floatParam ("a_start",    "A Start",     0.0f, 95.0f, 0.0f, "%", 0));
        addParam(mpc::floatParam ("a_end",      "A End",       5.0f, 100.0f, 100.0f, "%", 0));
        addParam(mpc::choiceParam("a_mode",     "A Mode",      playModes, 2));
        addParam(mpc::boolParam  ("a_rev",      "A Reverse",   false));
        addParam(mpc::choiceParam("a_eng",      "A Engine",    engines, 0));
        addParam(mpc::floatParam ("a_grain",    "A Grain Sz",  15.0f, 250.0f, 65.0f, "ms", 0));

        // Layer B
        addParam(mpc::choiceParam("b_sample",   "B Sample",    sampleNames, 2));
        addParam(mpc::floatParam ("b_level",    "B Level",     0.0f, 100.0f, 0.0f, "%", 0));
        addParam(mpc::floatParam ("b_pan",      "B Pan",       -100.0f, 100.0f, 0.0f, "%", 0));
        addParam(mpc::intParam   ("b_tune",     "B Tune",      -24, 24, 0, "st"));
        addParam(mpc::intParam   ("b_fine",     "B Fine",      -100, 100, 0, "ct"));
        addParam(mpc::floatParam ("b_start",    "B Start",     0.0f, 95.0f, 0.0f, "%", 0));
        addParam(mpc::floatParam ("b_end",      "B End",       5.0f, 100.0f, 100.0f, "%", 0));
        addParam(mpc::choiceParam("b_mode",     "B Mode",      playModes, 2));
        addParam(mpc::boolParam  ("b_rev",      "B Reverse",   false));
        addParam(mpc::choiceParam("b_eng",      "B Engine",    engines, 0));
        addParam(mpc::floatParam ("b_grain",    "B Grain Sz",  15.0f, 250.0f, 65.0f, "ms", 0));

        // Filter
        addParam(mpc::choiceParam("filt_mode",  "Filt Mode",   {"LP", "BP", "HP", "Notch"}, 0));
        addParam(mpc::logParam   ("cutoff",     "Cutoff",      40.0f, 18000.0f, 12000.0f, "Hz", 0));
        addParam(mpc::floatParam ("reso",       "Resonance",   0.0f, 95.0f, 15.0f, "%", 0));
        addParam(mpc::floatParam ("drive",      "Drive",       0.0f, 100.0f, 10.0f, "%", 0));
        addParam(mpc::floatParam ("filt_env",   "Filt Env",    -100.0f, 100.0f, 25.0f, "%", 0));
        addParam(mpc::floatParam ("key_trk",    "Key Track",   0.0f, 100.0f, 35.0f, "%", 0));
        addParam(mpc::floatParam ("vel_filt",   "Vel>Filt",    0.0f, 100.0f, 30.0f, "%", 0));

        // Envelopes
        addParam(mpc::logParam   ("amp_a",      "Amp Attack",  1.0f, 4000.0f, 5.0f, "ms", 0));
        addParam(mpc::logParam   ("amp_d",      "Amp Decay",   5.0f, 5000.0f, 300.0f, "ms", 0));
        addParam(mpc::floatParam ("amp_s",      "Amp Sustain", 0.0f, 100.0f, 85.0f, "%", 0));
        addParam(mpc::logParam   ("amp_r",      "Amp Release", 5.0f, 5000.0f, 250.0f, "ms", 0));
        addParam(mpc::logParam   ("mod_a",      "Mod Attack",  1.0f, 4000.0f, 15.0f, "ms", 0));
        addParam(mpc::logParam   ("mod_d",      "Mod Decay",   5.0f, 5000.0f, 450.0f, "ms", 0));
        addParam(mpc::floatParam ("mod_s",      "Mod Sustain", 0.0f, 100.0f, 40.0f, "%", 0));
        addParam(mpc::logParam   ("mod_r",      "Mod Release", 5.0f, 5000.0f, 350.0f, "ms", 0));

        // Modulation Station
        addParam(mpc::choiceParam("lfo1_shp",   "LFO1 Shape",  mpc::dsp::LFO::shapeNames(), 0));
        addParam(mpc::boolParam  ("lfo1_sync",  "LFO1 Sync",   false));
        addParam(mpc::logParam   ("lfo1_rate",  "LFO1 Rate",   0.05f, 20.0f, 1.5f, "Hz", 2));
        addParam(mpc::choiceParam("lfo1_div",   "LFO1 Div",    mpc::dsp::divisionNames(), mpc::dsp::kDivisionEighth));
        addParam(mpc::choiceParam("lfo1_dest",  "LFO1 Dest",   dests, 0));
        addParam(mpc::floatParam ("lfo1_amt",   "LFO1 Amt",    -100.0f, 100.0f, 0.0f, "%", 0));

        addParam(mpc::choiceParam("lfo2_shp",   "LFO2 Shape",  mpc::dsp::LFO::shapeNames(), 1));
        addParam(mpc::logParam   ("lfo2_rate",  "LFO2 Rate",   0.05f, 20.0f, 3.2f, "Hz", 2));
        addParam(mpc::choiceParam("lfo2_dest",  "LFO2 Dest",   dests, 1));
        addParam(mpc::floatParam ("lfo2_amt",   "LFO2 Amt",    -100.0f, 100.0f, 0.0f, "%", 0));

        addParam(mpc::choiceParam("mod_dest",   "ModEnv Dest", dests, 0));
        addParam(mpc::floatParam ("mod_amt",    "ModEnv Amt",  -100.0f, 100.0f, 0.0f, "%", 0));
        addParam(mpc::floatParam ("vel_amp",    "Vel>Amp",     0.0f, 100.0f, 75.0f, "%", 0));

        addParam(mpc::boolParam  ("zero_snap",  "Zero Snap",   true));
        addParam(mpc::choiceParam("a_loop_type","A Loop Type", {"Forward", "Fwd-Rev"}, 0));
        addParam(mpc::choiceParam("b_loop_type","B Loop Type", {"Forward", "Fwd-Rev"}, 0));

        // Load bundled WAV bank in constructor (never in process)
        bank_.loadAll();

        // Built-in programs showcasing CR8 features
        addProgram("Warm Pad", {
            -6, 120, 0, 0,
            0, 80, -20, 0, 0, 0, 100, 2, 0, 0, 65,
            4, 55, 20, 12, 5, 0, 100, 2, 0, 0, 65,
            0, 4200, 20, 15, 30, 40, 25,
            350, 900, 85, 800, 400, 1200, 50, 900,
            0, 0, 0.4f, mpc::dsp::kDivisionQuarter, 0, 18,
            1, 3.5f, 1, 6, 0, 0, 65, 1, 0, 0
        });
        addProgram("Freeze Cloud", {
            -6, 150, 0, 30,
            3, 85, -30, 0, 0, 22, 95, 3, 0, 1, 95,
            2, 75, 30, 12, -5, 18, 90, 3, 0, 1, 120,
            0, 6500, 25, 10, 20, 30, 20,
            250, 800, 90, 1200, 300, 900, 60, 1000,
            1, 0, 0.25f, mpc::dsp::kDivisionHalf, 2, 35,
            0, 0.8f, 3, 40, 0, 15, 50, 1, 1, 1
        });
        addProgram("Split KeysBass", {
            -5, 100, 1, 0,
            1, 95, 0, 0, 0, 0, 100, 0, 0, 0, 50,
            2, 90, 0, 0, 0, 0, 100, 0, 0, 0, 50,
            0, 9000, 18, 22, 35, 35, 40,
            3, 350, 75, 180, 5, 280, 25, 200,
            0, 0, 2.0f, mpc::dsp::kDivisionEighth, 0, 0,
            0, 4.5f, 1, 5, 0, 10, 85, 1, 0, 0
        });
        addProgram("Glitch Loop", {
            -6, 130, 0, 0,
            5, 90, 0, 0, 0, 0, 100, 2, 0, 0, 45,
            7, 35, 0, 0, 0, 10, 90, 2, 1, 2, 80,
            0, 5200, 40, 35, 45, 20, 50,
            2, 220, 80, 120, 5, 180, 20, 150,
            3, 1, 2.0f, mpc::dsp::kDivisionSixteenth, 0, 45,
            4, 6.0f, 3, 50, 1, 0, 70, 1, 1, 1
        });
        addProgram("Tape Organ", {
            -6, 110, 0, 15,
            6, 85, -15, 0, 0, 0, 100, 2, 0, 2, 60,
            0, 45, 15, 0, 7, 0, 100, 2, 0, 0, 60,
            0, 3600, 15, 40, 15, 25, 20,
            12, 400, 90, 280, 20, 500, 40, 300,
            0, 0, 5.2f, mpc::dsp::kDivisionEighth, 1, 10,
            1, 0.7f, 0, 12, 0, 0, 55, 1, 0, 0
        });
        addProgram("Bell Pluck", {
            -6, 125, 0, 0,
            2, 80, -25, 0, 0, 0, 100, 1, 0, 0, 50,
            3, 75, 25, 12, 4, 0, 100, 1, 0, 0, 50,
            0, 8500, 22, 12, 50, 45, 45,
            2, 600, 20, 450, 2, 350, 10, 350,
            0, 0, 1.8f, mpc::dsp::kDivisionEighth, 3, 25,
            0, 3.0f, 1, 4, 0, 20, 85, 1, 0, 0
        });

        // MPE: appended LAST so parameter indices remain permanent
        mpc::MpeOptions mpeOpts;
        mpeOpts.destinations = {"Pitch", "Cutoff", "Reso", "Start", "Amp", "Pan"};
        mpeOpts.pressDest = 1; // Cutoff
        mpeOpts.slideDest = 3; // Start
        enableMpe(mpeOpts);
    }

    void prepare(double sampleRate, int maxBlockSize) override
    {
        (void)maxBlockSize;
        sampleRate_ = (float)sampleRate;
        for (auto& v : voices_) v.setSampleRate(sampleRate);
        lfo1_.setSampleRate(sampleRate);
        lfo2_.setSampleRate(sampleRate);
        volSmooth_.setTime(15.0f, sampleRate);
        cutoffSmooth_.setTime(10.0f, sampleRate);
        reset();
    }

    void reset() override
    {
        alloc_.reset();
        mpeIn_.reset();
        for (auto& v : voices_) v.reset();
        lfo1_.reset();
        lfo2_.reset();
        volSmooth_.snap(mpc::dsp::dbToGain(get(kVolume)));
        cutoffSmooth_.snap(get(kCutoff));
        modWheel_ = 0.0f;
    }

    void process(mpc::ProcessContext& ctx) override
    {
        const mpc::MpeSettings mpeCfg = mpe();
        const mpc::MpePerformance mpePerf = mpePerformance();
        mpeIn_.setSettings(mpeCfg);

        const int layerMode = getInt(kLayerMode);
        const int aSample = mpc::clamp(getInt(kASample), 0, kNumSamples - 1);
        const int bSample = mpc::clamp(getInt(kBSample), 0, kNumSamples - 1);
        const float aStart = get(kAStart) * 0.01f;
        const float aEnd   = get(kAEnd) * 0.01f;
        const bool aRev    = getBool(kAReverse);
        const float bStart = get(kBStart) * 0.01f;
        const float bEnd   = get(kBEnd) * 0.01f;
        const bool bRev    = getBool(kBReverse);

        auto startVoice = [&](int vIdx, int note, int vel, int ch) {
            Voice& v = voices_[vIdx];
            v.note = note;
            v.velocity = (float)vel / 127.0f;
            v.targetNote = (float)note;
            if (get(kGlide) < 1.0f || !v.ampEnv.isActive())
                v.currentNote = (float)note;

            v.playA = true;
            v.playB = true;
            if (layerMode == 1)      { v.playA = (note < 48); v.playB = (note >= 48); } // Split C3
            else if (layerMode == 2) { v.playA = (note < 60); v.playB = (note >= 60); } // Split C4
            else if (layerMode == 3) { v.playA = (vel < 80);  v.playB = (vel >= 64);  } // Vel Split

            const double lenA = (double)bank_.entries[aSample].data.size();
            const double lenB = (double)bank_.entries[bSample].data.size();
            const bool zSnap = getBool(kZeroSnap);
            double sPosA = (aRev ? aEnd : aStart) * (lenA - 1.0);
            double sPosB = (bRev ? bEnd : bStart) * (lenB - 1.0);
            if (zSnap)
            {
                sPosA = LayerReader::snapZeroCrossing(bank_.entries[aSample].data, sPosA);
                sPosB = LayerReader::snapZeroCrossing(bank_.entries[bSample].data, sPosB);
            }
            v.readerA.reset(sPosA, aRev);
            v.readerB.reset(sPosB, bRev);

            v.pressSmooth.snap(mpeIn_.pressure(ch));
            v.slideSmooth.snap(mpeIn_.slide(ch));
            v.ampEnv.noteOn();
            v.modEnv.noteOn();
        };

        // Update envelope & LFO settings once per block
        const float ampA = get(kAmpAttack), ampD = get(kAmpDecay), ampS = get(kAmpSustain) * 0.01f, ampR = get(kAmpRelease);
        const float modA = get(kModAttack), modD = get(kModDecay), modS = get(kModSustain) * 0.01f, modR = get(kModRelease);

        lfo1_.setShape(getInt(kLfo1Shape));
        if (getBool(kLfo1Sync))
        {
            lfo1_.setTempoSync(ctx.transport.bpm, mpc::dsp::divisionBeats(getInt(kLfo1Div)));
            if (ctx.transport.playing) lfo1_.syncToPpq(ctx.transport.ppqPos);
        }
        else
        {
            lfo1_.setFrequency(get(kLfo1Rate));
        }
        lfo2_.setShape(getInt(kLfo2Shape));
        lfo2_.setFrequency(get(kLfo2Rate));

        const int aMode = getInt(kAMode), bMode = getInt(kBMode);
        const int aEng  = getInt(kAEngine), bEng = getInt(kBEngine);
        const float aGrain = get(kAGrainSz), bGrain = get(kBGrainSz);
        const float aLvl = get(kALevel) * 0.01f, bLvl = get(kBLevel) * 0.01f;
        const float aPan = get(kAPan) * 0.01f,   bPan = get(kBPan) * 0.01f;
        const float aTune = get(kATune) + get(kAFine) * 0.01f;
        const float bTune = get(kBTune) + get(kBFine) * 0.01f;

        const int filtMode = getInt(kFiltMode);
        const float reso = get(kReso) * 0.01f;
        const float drive = 1.0f + get(kDrive) * 0.06f;
        const float filtEnvAmt = get(kFiltEnv) * 0.01f;
        const float keyTrk = get(kKeyTrack) * 0.01f;
        const float velFilt = get(kVelFilt) * 0.01f;
        const float velAmp = get(kVelAmp) * 0.01f;
        const float width = get(kWidth) * 0.01f;
        const float glideMs = get(kGlide);
        const float glideCoef = glideMs > 0.5f ? 1.0f - std::exp(-1.0f / (glideMs * 0.001f * sampleRate_)) : 1.0f;

        const int lfo1Dest = getInt(kLfo1Dest);
        const float lfo1Amt = get(kLfo1Amt) * 0.01f;
        const int lfo2Dest = getInt(kLfo2Dest);
        const float lfo2Amt = get(kLfo2Amt) * 0.01f;
        const int modDest = getInt(kModEnvDest);
        const float modAmt = get(kModEnvAmt) * 0.01f;

        volSmooth_.setTarget(mpc::dsp::dbToGain(get(kVolume)));
        cutoffSmooth_.setTarget(get(kCutoff));

        float* outL = ctx.outputs[0];
        float* outR = ctx.outputs[1];
        int midiIdx = 0;

        for (int i = 0; i < ctx.numFrames; ++i)
        {
            while (midiIdx < ctx.numMidiEvents && ctx.midi[midiIdx].sampleOffset <= i)
            {
                const mpc::MidiEvent& e = ctx.midi[midiIdx++];
                if (mpeIn_.handle(e)) continue;
                if (e.isNoteOn())
                {
                    int v = alloc_.noteOn(e.note(), e.velocity(), nullptr, e.channel());
                    startVoice(v, e.note(), e.velocity(), e.channel());
                }
                else if (e.isNoteOff())
                {
                    int v = alloc_.noteOff(e.note(), mpeCfg.enabled ? e.channel() : -1);
                    if (v >= 0)
                    {
                        // Launch (one-shot) mode ignores noteOff for ampEnv? No, Launch plays through until finished or retriggered;
                        // if both active layers are Launch, let ampEnv sustain until finished, else release normally.
                        const bool onlyLaunch = (!voices_[v].playA || aMode == 1) && (!voices_[v].playB || bMode == 1);
                        if (!onlyLaunch)
                        {
                            voices_[v].ampEnv.noteOff();
                            voices_[v].modEnv.noteOff();
                        }
                    }
                }
                else if (e.isController())
                {
                    if (e.controller() == 64)
                        alloc_.setSustain(e.controllerValue() >= 64, [&](int v) {
                            voices_[v].ampEnv.noteOff();
                            voices_[v].modEnv.noteOff();
                        });
                    else if (e.controller() == 1)
                        modWheel_ = (float)e.controllerValue() / 127.0f;
                }
                else if (e.isPitchBend())
                {
                    alloc_.setPitchBend(e.pitchBend());
                }
                else if (e.isAllNotesOff())
                {
                    alloc_.allNotesOff([&](int v) {
                        voices_[v].ampEnv.noteOff();
                        voices_[v].modEnv.noteOff();
                    });
                }
            }

            const float lfo1Val = lfo1_.process();
            const float lfo2Val = lfo2_.process();
            const float baseCutoff = cutoffSmooth_.process();
            const float masterGain = volSmooth_.process();

            float mixL = 0.0f, mixR = 0.0f;

            for (int vIdx = 0; vIdx < kNumVoices; ++vIdx)
            {
                if (!alloc_.slot(vIdx).active) continue;
                Voice& v = voices_[vIdx];
                if ((i & 15) == 0)
                {
                    v.ampEnv.set(ampA, ampD, ampS, ampR);
                    v.modEnv.set(modA, modD, modS, modR);
                }

                const float ampE = v.ampEnv.process();
                const float modE = v.modEnv.process();
                if (!v.ampEnv.isActive())
                {
                    alloc_.voiceFinished(vIdx);
                    continue;
                }

                v.currentNote += glideCoef * (v.targetNote - v.currentNote);
                const int ch = alloc_.slot(vIdx).channel;

                v.pressSmooth.setTarget(mpeIn_.pressure(ch));
                v.slideSmooth.setTarget(mpeIn_.slide(ch));
                const float press = mpePerf.pressOn ? v.pressSmooth.process() : 0.0f;
                const float slide = mpePerf.slideOn ? (v.slideSmooth.process() * 2.0f - 1.0f) : 0.0f;

                // Accumulate modulation targets: 0=Cutoff, 1=Pitch, 2=Start, 3=Pan, 4=Level
                float modPitch = mpeIn_.bendSemitones(ch)
                               + (mpeCfg.enabled ? mpeIn_.masterBend() * 2.0f : alloc_.bendSemitones());
                float modCutOct = filtEnvAmt * modE * 4.0f;
                float modReso = 0.0f;
                float modStart = 0.0f;
                float modPan = 0.0f;
                float modAmp = 1.0f;

                auto applyDest = [&](int dest, float val) {
                    switch (dest)
                    {
                        case 0: modCutOct += val * 3.5f; break;
                        case 1: modPitch  += val * 2.0f + modWheel_ * 0.25f; break;
                        case 2: modStart  += val * 0.4f; break;
                        case 3: modPan    += val * 0.8f; break;
                        case 4: modAmp    *= mpc::clamp(1.0f + val * 0.5f, 0.0f, 1.5f); break;
                    }
                };
                applyDest(lfo1Dest, lfo1Val * lfo1Amt);
                applyDest(lfo2Dest, lfo2Val * lfo2Amt);
                applyDest(modDest,  modE * modAmt);

                // MPE destinations: {"Pitch", "Cutoff", "Reso", "Start", "Amp", "Pan"}
                auto applyMpeDest = [&](int dest, float val) {
                    switch (dest)
                    {
                        case 0: modPitch  += val * 12.0f; break;
                        case 1: modCutOct += val * 4.0f; break;
                        case 2: modReso   += val * 0.5f; break;
                        case 3: modStart  += val * 0.4f; break;
                        case 4: modAmp    *= mpc::clamp(1.0f + val * 0.6f, 0.1f, 1.8f); break;
                        case 5: modPan    += val * 0.8f; break;
                    }
                };
                if (mpePerf.pressOn) applyMpeDest(mpePerf.pressDest, press * mpePerf.pressDepth);
                if (mpePerf.slideOn) applyMpeDest(mpePerf.slideDest, slide * mpePerf.slideDepth);

                const bool zeroSnap = getBool(kZeroSnap);
                const int aLoopType = getInt(kALoopType);
                const int bLoopType = getInt(kBLoopType);
                float vL = 0.0f, vR = 0.0f;
                if (v.playA && aLvl > 0.001f)
                {
                    float sA = v.readerA.render(bank_.entries[aSample], sampleRate_,
                        (v.currentNote - bank_.entries[aSample].rootNote) + aTune + modPitch,
                        aStart + modStart, aEnd, aMode, aRev, aEng, aGrain, zeroSnap, aLoopType);
                    float pA = mpc::clamp(aPan + modPan, -1.0f, 1.0f);
                    float gL = 0.707f * (1.0f - pA), gR = 0.707f * (1.0f + pA);
                    vL += sA * aLvl * gL;
                    vR += sA * aLvl * gR;
                }
                if (v.playB && bLvl > 0.001f)
                {
                    float sB = v.readerB.render(bank_.entries[bSample], sampleRate_,
                        (v.currentNote - bank_.entries[bSample].rootNote) + bTune + modPitch,
                        bStart + modStart, bEnd, bMode, bRev, bEng, bGrain, zeroSnap, bLoopType);
                    float pB = mpc::clamp(bPan + modPan, -1.0f, 1.0f);
                    float gL = 0.707f * (1.0f - pB), gR = 0.707f * (1.0f + pB);
                    vL += sB * bLvl * gL;
                    vR += sB * bLvl * gR;
                }

                // Update SVF every 16 samples to keep ARMv7 CPU low
                if ((i & 15) == 0)
                {
                    float keyOct = ((v.currentNote - 60.0f) / 12.0f) * keyTrk;
                    float velOct = v.velocity * velFilt * 2.5f;
                    float cutHz = baseCutoff * std::exp2(modCutOct + keyOct + velOct);
                    v.svfL.set(cutHz, mpc::clamp(reso + modReso, 0.0f, 0.96f));
                    v.svfR.set(cutHz, mpc::clamp(reso + modReso, 0.0f, 0.96f));
                    v.svfL.setDrive(drive);
                    v.svfR.setDrive(drive);
                }

                vL = mpc::dsp::flushDenormal(v.svfL.process(vL, filtMode));
                vR = mpc::dsp::flushDenormal(v.svfR.process(vR, filtMode));

                const float velGain = (1.0f - velAmp) + velAmp * v.velocity;
                const float g = ampE * velGain * modAmp;
                mixL += vL * g;
                mixR += vR * g;
            }

            // Stereo width (Mid/Side) + Master gain
            const float mid = 0.5f * (mixL + mixR);
            const float side = 0.5f * (mixL - mixR) * width;
            outL[i] = mpc::dsp::flushDenormal(mpc::dsp::fastTanh((mid + side) * masterGain));
            outR[i] = mpc::dsp::flushDenormal(mpc::dsp::fastTanh((mid - side) * masterGain));
        }
    }

private:
    static mpc::PluginInfo makeInfo()
    {
        mpc::PluginInfo info;
        info.name       = "Kre8ive Sampler";
        info.vendor     = "planist79";
        info.uniqueId   = MPC_FOURCC('P', 'W', 'C', 's');
        info.numInputs  = 0;
        info.numOutputs = 2;
        info.isInstrument = true;
        return info;
    }

    SampleBank bank_;
    mpc::dsp::VoiceAllocator<kNumVoices> alloc_;
    mpc::dsp::MpeInput mpeIn_;
    Voice voices_[kNumVoices];
    mpc::dsp::LFO lfo1_, lfo2_;
    mpc::dsp::Smoother volSmooth_, cutoffSmooth_;
    float sampleRate_ = 44100.0f;
    float modWheel_ = 0.0f;
};

MPC_PLUGIN_ENTRY(Kre8iveSampler)
