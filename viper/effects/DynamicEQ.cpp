#include "DynamicEQ.h"
#include "../constants.h"
#include <algorithm>
#include <cmath>

using viper::DynamicEqDetectorParams;

static constexpr float kGainChangeThreshold = 0.1f;
static constexpr float kOvershootRangeDb = 12.0f;
static constexpr float kMinEnvelope = 1e-20f;

DynamicEQ::DynamicEQ() :
    enable_(false),
    sampling_rate_(VIPER_DEFAULT_SAMPLING_RATE),
    band_count_(0) {
    for (uint32_t i = 0; i < kMaxBands; i++) {
        params_[i].frequency = 1000.0f;
        params_[i].q = 1.0f;
        params_[i].target_gain_db = 0.0f;
        params_[i].threshold_db = -24.0f;
        params_[i].attack_ms = 10.0f;
        params_[i].release_ms = 100.0f;
        params_[i].filter_type = MultiBiquad::PEAK;
    }

    Reset();
}

void DynamicEQ::Process(float *samples, const uint32_t size) {
    if (!enable_) return;
    if (band_count_ == 0) return;
    if (size == 0) return;

    const uint32_t frame_count = size * 2;

    for (uint32_t b = 0; b < band_count_; b++) {
        auto &band = state_[b];
        if (!band.valid) continue;
        const double attack_coeff = band.attack_coeff;
        const double release_coeff = band.release_coeff;
        double env_l = band.envelope_l;
        double env_r = band.envelope_r;
        double smoothed_gain = band.smoothed_gain_db;
        float last_applied = band.last_applied_gain_db;
        const float target_gain = params_[b].target_gain_db;
        const float threshold = params_[b].threshold_db;

        for (uint32_t i = 0; i < frame_count; i += 2) {
            const auto sample_l = static_cast<double>(samples[i]);
            const auto sample_r = static_cast<double>(samples[i + 1]);

            double key_l = sample_l;
            double key_r = sample_r;
            for (uint32_t j = 0; j < band.detector_stages; ++j) {
                key_l = band.detector_l[j].ProcessSample(key_l);
                key_r = band.detector_r[j].ProcessSample(key_r);
            }
            const double power_l = key_l * key_l;
            const double power_r = key_r * key_r;

            const double smooth_coeff_l = power_l > env_l ? attack_coeff : release_coeff;
            env_l += smooth_coeff_l * (power_l - env_l);

            const double smooth_coeff_r = power_r > env_r ? attack_coeff : release_coeff;
            env_r += smooth_coeff_r * (power_r - env_r);

            double rms_linear = sqrt(std::max(env_l, env_r));
            if (rms_linear < kMinEnvelope) rms_linear = kMinEnvelope;

            const double envelope_db = 20.0 * log10(rms_linear);

            const double overshoot = envelope_db - static_cast<double>(threshold);
            double desired_gain_db = 0.0;
            if (overshoot > 0.0) {
                double ratio = overshoot / static_cast<double>(kOvershootRangeDb);
                if (ratio > 1.0) ratio = 1.0;
                desired_gain_db = static_cast<double>(target_gain) * ratio;
            }

            const double gain_coeff = fabs(desired_gain_db) > fabs(smoothed_gain)
                                          ? attack_coeff
                                          : release_coeff;
            smoothed_gain += gain_coeff * (desired_gain_db - smoothed_gain);

            // Return filtered modes to unity even if the remaining gain is smaller
            // than the coefficient update step. Keep legacy broadband rounding.
            const bool settled = band.detector_stages && desired_gain_db == 0.0
                                 && fabs(smoothed_gain) < kGainChangeThreshold / 2;
            const auto current_gain_db =
                settled ? 0.0f : static_cast<float>(smoothed_gain);
            if ((settled && last_applied != 0.0f)
                || fabs(current_gain_db - last_applied) > kGainChangeThreshold) {
                ConfigureApplicationFilter(b, current_gain_db);
                last_applied = current_gain_db;
            }

            samples[i] = static_cast<float>(apply_l_[b].ProcessSample(sample_l));
            samples[i + 1] = static_cast<float>(apply_r_[b].ProcessSample(sample_r));
        }

        band.envelope_l = env_l;
        band.envelope_r = env_r;
        band.smoothed_gain_db = smoothed_gain;
        band.last_applied_gain_db = last_applied;
    }
}

void DynamicEQ::Reset() {
    for (uint32_t i = 0; i < kMaxBands; i++) {
        ResetBand(i);
    }
}

bool DynamicEQ::ValidApplicationFilter(const uint32_t band) const {
    const auto &p = params_[band];
    return p.frequency > 0 && p.frequency < sampling_rate_ * 0.5 && p.q > 0
           && std::isfinite(p.q);
}

void DynamicEQ::RetuneBand(const uint32_t band, const bool tuning_changed) {
    auto &s = state_[band];
    const auto mode = params_[band].detector.mode;
    if (!s.valid || !ValidApplicationFilter(band)
        || (tuning_changed && mode == DynamicEqDetectorParams::kBandLinked)) {
        ResetBand(band);
        return;
    }
    // A correction edit does not change a custom detector's history. Preserve
    // the original unity-gain refresh on edits to a broadband band.
    if (mode == DynamicEqDetectorParams::kBroadband) s.last_applied_gain_db = 0.0f;
    ConfigureApplicationFilter(band, s.last_applied_gain_db);
}

void DynamicEQ::ResetBand(const uint32_t band) {
    const auto &p = params_[band];
    auto &s = state_[band];
    s = {};
    apply_l_[band].Reset();
    apply_r_[band].Reset();

    if (!ValidApplicationFilter(band)) return;

    const auto &d = p.detector;
    if (d.mode == DynamicEqDetectorParams::kBandLinked) {
        s.detector_stages = 1;
        s.detector_l[0].RefreshFilter(
            MultiBiquad::BAND_PASS, 0.0f, p.frequency, sampling_rate_, p.q, false
        );
    } else if (d.mode == DynamicEqDetectorParams::kCustom) {
        if (d.low_hz < 20 || d.low_hz >= d.high_hz || d.high_hz > 20000
            || d.high_hz >= sampling_rate_ * 0.5)
            return;

        // Fourth-order Butterworth at each edge, less resonant section first.
        constexpr float q[] = {0.54119610f, 1.30656296f};
        s.detector_stages = 4;
        for (uint32_t i = 0; i < 2; ++i) {
            s.detector_l[i].RefreshFilter(
                MultiBiquad::HIGH_PASS, 0.0f, d.low_hz, sampling_rate_, q[i], false
            );
            s.detector_l[i + 2].RefreshFilter(
                MultiBiquad::LOW_PASS, 0.0f, d.high_hz, sampling_rate_, q[i], false
            );
        }
    }
    s.detector_r = s.detector_l;
    RecalcAttackRelease(band);
    ConfigureApplicationFilter(band, 0.0f);
    s.valid = true;
}

void DynamicEQ::SetBandDetector(
    const uint32_t band, const DynamicEqDetectorParams &detector
) {
    if (band >= kMaxBands) return;
    auto &old = params_[band].detector;
    if (old == detector) return;
    const bool reset =
        old.mode != detector.mode || detector.mode == DynamicEqDetectorParams::kCustom;
    old = detector;
    if (reset) ResetBand(band);
}

void DynamicEQ::SetEnable(const bool enable) {
    if (enable_ != enable) {
        if (enable) Reset();
        enable_ = enable;
    }
}

void DynamicEQ::SetBandCount(uint32_t count) {
    if (count > kMaxBands) count = kMaxBands;
    if (band_count_ != count) {
        band_count_ = count;
        Reset();
    }
}

void DynamicEQ::SetSamplingRate(const uint32_t sampling_rate) {
    if (sampling_rate_ != sampling_rate) {
        sampling_rate_ = sampling_rate;
        Reset();
    }
}

void DynamicEQ::SetBandFrequency(const uint32_t band, const float value) {
    const bool changed = params_[band].frequency != value;
    params_[band].frequency = value;
    RetuneBand(band, changed);
}

void DynamicEQ::SetBandQ(const uint32_t band, const float value) {
    const bool changed = params_[band].q != value;
    params_[band].q = value;
    RetuneBand(band, changed);
}

void DynamicEQ::SetBandGain(const uint32_t band, const float value) {
    params_[band].target_gain_db = value;
}

void DynamicEQ::SetBandThreshold(const uint32_t band, const float value) {
    params_[band].threshold_db = value;
}

void DynamicEQ::SetBandAttack(const uint32_t band, const float value) {
    params_[band].attack_ms = value;
    RecalcAttackRelease(band);
}

void DynamicEQ::SetBandRelease(const uint32_t band, const float value) {
    params_[band].release_ms = value;
    RecalcAttackRelease(band);
}

void DynamicEQ::SetBandFilterType(const uint32_t band, const int value) {
    MultiBiquad::FilterType resolved;
    switch (value) {
        case 0:
        case MultiBiquad::PEAK:
            resolved = MultiBiquad::PEAK;
            break;
        case 1:
        case MultiBiquad::LOW_SHELF:
            resolved = MultiBiquad::LOW_SHELF;
            break;
        case 2:
        case MultiBiquad::HIGH_SHELF:
            resolved = MultiBiquad::HIGH_SHELF;
            break;
        default:
            resolved = MultiBiquad::PEAK;
            break;
    }
    params_[band].filter_type = resolved;
    RetuneBand(band, false);
}

void DynamicEQ::RecalcAttackRelease(const uint32_t band) {
    const auto attack_sec = static_cast<double>(params_[band].attack_ms) / 1000.0;
    const auto release_sec = static_cast<double>(params_[band].release_ms) / 1000.0;
    const auto sr = static_cast<double>(sampling_rate_);

    if (attack_sec > 0.0) {
        state_[band].attack_coeff = 1.0 - exp(-1.0 / (attack_sec * sr));
    } else {
        state_[band].attack_coeff = 1.0;
    }

    if (release_sec > 0.0) {
        state_[band].release_coeff = 1.0 - exp(-1.0 / (release_sec * sr));
    } else {
        state_[band].release_coeff = 1.0;
    }
}

void DynamicEQ::ConfigureApplicationFilter(const uint32_t band, const float gain_db) {
    apply_l_[band].RefreshFilter(
        params_[band].filter_type,
        gain_db,
        params_[band].frequency,
        sampling_rate_,
        params_[band].q,
        false
    );
    apply_r_[band].RefreshFilter(
        params_[band].filter_type,
        gain_db,
        params_[band].frequency,
        sampling_rate_,
        params_[band].q,
        false
    );
}
