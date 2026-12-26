#include "viper/ViPER.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace {
using Detector = viper::DynamicEqDetectorParams;
using Audio = std::vector<float>;

void Check(bool ok, const char *reason) {
    if (!ok) {
        std::fprintf(stderr, "FAIL: %s\n", reason);
        std::exit(1);
    }
}

// A burst on the left drives a much quieter probe on the right via stereo linking.
Audio Signal(unsigned rate, double burst, double probe = 6000) {
    Audio x(2 * rate);
    for (unsigned i = 0; i < rate; ++i) {
        const double t = static_cast<double>(i) / rate;
        const double phase = 2 * M_PI * t;
        if (t >= 0.2 && t < 0.4) x[2 * i] = 0.25 * sin(burst * phase);
        x[2 * i + 1] = 0.008 * sin(probe * phase);
    }
    return x;
}

double Gain(const Audio &x, unsigned start_ms = 300) {
    const auto rate = x.size() / 2;
    double power = 0;
    for (size_t i = start_ms * rate / 1000; i < (start_ms + 80) * rate / 1000; ++i) {
        const double sample = x[2 * i + 1];
        power += sample * sample;
    }
    return 10 * log10(2 * power / (80 * rate / 1000) / (0.008 * 0.008));
}

Audio Render(DynamicEQ &eq, Audio x, unsigned block = 137) {
    const unsigned size = x.size() / 2;
    for (unsigned i = 0; i < size; i += block) {
        eq.Process(&x[2 * i], std::min(block, size - i));
    }
    for (float sample : x)
        Check(std::isfinite(sample), "non-finite sample");
    return x;
}

// Even a zero-dB application biquad can round near-zero samples.
bool Unchanged(const Audio &a, const Audio &b) {
    return std::equal(a.begin(), a.end(), b.begin(), [](float x, float y) {
        return fabs(x - y) < 1e-7;
    });
}

void Configure(DynamicEQ &eq, unsigned band) {
    eq.SetBandFrequency(band, 6000);
    eq.SetBandQ(band, 1.2f);
    eq.SetBandGain(band, -6);
    eq.SetBandThreshold(band, -30);
    eq.SetBandAttack(band, 2);
    eq.SetBandRelease(band, 20);
}

void TestModes(unsigned rate) {
    DynamicEQ eq;
    eq.SetSamplingRate(rate);
    eq.SetBandCount(1);
    Configure(eq, 0);
    eq.SetEnable(true);
    const auto bass = Signal(rate, 120);
    const auto treble = Signal(rate, 12000);
    const auto broadband = Render(eq, bass);
    Check(fabs(Gain(broadband) + 6) < 0.2, "default Broadband");

    eq.SetBandDetector(0, {Detector::kBandLinked});
    Check(Unchanged(Render(eq, bass), bass), "linked detector responded to bass");
    Check(fabs(Gain(Render(eq, Signal(rate, 6000))) + 6) < 0.2, "linked center");

    eq.SetBandDetector(0, {Detector::kCustom, 9000, 15000});
    const auto rejected = Render(eq, bass);
    eq.Reset();
    const auto triggered = Render(eq, treble);
    std::printf(
        "%u Hz: Broadband 120 Hz %.2f dB, Custom 120 Hz %.2f dB, "
        "Custom 12 kHz %.2f dB\n",
        rate,
        Gain(broadband),
        Gain(rejected),
        Gain(triggered)
    );
    Check(Unchanged(rejected, bass), "custom detector leaked into audio");
    Check(fabs(Gain(triggered) + 6) < 0.2, "independent detector");
    Check(fabs(Gain(triggered, 700)) < 0.01, "release to unity");
    eq.Reset();
    Check(Render(eq, treble, rate) == triggered, "buffer partitioning");
    eq.SetBandDetector(0, {Detector::kCustom, 6500, 7000});
    Check(fabs(Gain(Render(eq, treble))) < 0.01, "live custom retuning");
    eq.SetBandDetector(0, {});
    Check(Render(eq, bass) == broadband, "switch back to Broadband");

    eq.SetBandDetector(0, {Detector::kCustom});
    eq.SetSamplingRate(30000);
    Check(Render(eq, treble) == treble, "Nyquist bypass");
    eq.SetSamplingRate(rate);
    Check(Render(eq, treble) == triggered, "rate change");
    eq.SetEnable(false);
    Check(Render(eq, treble) == treble, "disabled");
}

void TestRetuning() {
    DynamicEQ eq;
    eq.SetSamplingRate(48000);
    eq.SetBandCount(2);
    eq.SetEnable(true);
    Configure(eq, 0);
    Configure(eq, 1);
    eq.SetBandDetector(0, {Detector::kCustom, 15000, 9000});
    eq.SetBandDetector(1, {Detector::kBandLinked});
    eq.SetBandQ(1, 8);
    const auto treble = Signal(48000, 12000);
    Check(
        Unchanged(Render(eq, treble), treble), "narrow linked Q and invalid first range"
    );
    eq.SetBandQ(1, 0.5f);
    Check(Gain(Render(eq, treble)) < -5.8, "wide linked Q");
    eq.SetBandQ(1, 8);
    eq.SetBandFrequency(1, 12000);
    Check(Gain(Render(eq, Signal(48000, 12000, 12000))) < -5.8, "linked frequency");
    eq.SetBandDetector(0, {Detector::kCustom});
    eq.SetBandFrequency(1, 6000);
    Check(Gain(Render(eq, treble)) < -5.8, "first detector independent of second");
    Check(fabs(Gain(Render(eq, Signal(48000, 21000)))) < 0.01, "upper cutoff");
}

void TestShelves() {
    DynamicEQ eq;
    eq.SetSamplingRate(48000);
    eq.SetBandCount(1);
    Configure(eq, 0);
    eq.SetBandQ(0, 8);
    eq.SetEnable(true);
    for (int type : {1, 2}) {
        eq.SetBandFilterType(0, type);
        for (int mode :
             {Detector::kBroadband, Detector::kBandLinked, Detector::kCustom}) {
            eq.SetBandDetector(0, {mode, 4000, 8000});
            for (float gain : {-12.0f, 12.0f}) {
                eq.Reset();
                eq.SetBandGain(0, gain);
                const auto result = Render(eq, Signal(48000, 6000));
                Check(fabs(Gain(result) - gain / 2) < 0.2, "shelf midpoint gain");
            }
        }
    }
}

void TestDispatch() {
    using namespace viper::params;
    ViPER dsp;
    viper::ViPERParams params{};
    params.dynamic_eq.enable = true;
    params.dynamic_eq.band_count = 1;
    params.dynamic_eq.bands[0] = {6000, 1.2f, -6, -30, 2, 20, 0};
    params.dynamic_eq.detectors[0] = {Detector::kCustom, 8000, 14000};
    viper::ParamValue snapshot;
    snapshot.type = viper::ParamValueType::kBytes;
    snapshot.bytes = reinterpret_cast<const uint8_t *>(&params);
    snapshot.byte_count = sizeof(params);
    Check(dsp.DispatchParamValue(kParamSetFullParams, snapshot), "full settings");
    const auto &eq = dsp.CurrentParams().dynamic_eq;
    Check(eq == params.dynamic_eq, "detector snapshot");
    snapshot.byte_count -= sizeof(params.dynamic_eq.detectors);
    Check(dsp.DispatchParamValue(kParamSetFullParams, snapshot), "legacy settings");
    Check(eq.detectors[0] == Detector{} && !(eq == params.dynamic_eq), "legacy reset");
    snapshot.byte_count--;
    Check(!dsp.DispatchParamValue(kParamSetFullParams, snapshot), "truncated settings");

    auto set = [&](int id, int value, int index = 0) {
        viper::ParamValue p;
        p.index = index;
        p.int_value = value;
        return dsp.DispatchParamValue(id, p);
    };
    Check(
        set(kParamDynamicEqBandDetectorLowHz, 8000)
            && set(kParamDynamicEqBandDetectorHighHz, 14000)
            && set(kParamDynamicEqBandDetectorMode, Detector::kCustom)
            && eq == params.dynamic_eq,
        "indexed settings"
    );
    Check(
        !set(kParamDynamicEqBandDetectorMode, 3)
            && !set(kParamDynamicEqBandDetectorHighHz, 1000, 10)
            && !set(kParamDynamicEqBandDetectorLowHz, 8000, -1)
            && !dsp.DispatchParamValue(kParamDynamicEqBandDetectorMode, snapshot),
        "invalid indexed settings"
    );
}
} // namespace

int main() {
    for (unsigned rate : {32000, 44100, 48000, 96000})
        TestModes(rate);
    TestRetuning();
    TestShelves();
    TestDispatch();
    return 0;
}
