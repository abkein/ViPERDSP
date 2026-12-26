#pragma once

#include "../../include/ViPERParams.h"
#include "../utils/MultiBiquad.h"
#include <array>

class DynamicEQ {
public:
    static constexpr uint32_t kMaxBands = 10;

    DynamicEQ();

    void Process(float *samples, uint32_t size);
    void Reset();

    void SetEnable(bool enable);
    void SetBandCount(uint32_t count);
    void SetSamplingRate(uint32_t sampling_rate);

    void SetBandFrequency(uint32_t band, float value);
    void SetBandGain(uint32_t band, float value);
    void SetBandQ(uint32_t band, float value);
    void SetBandThreshold(uint32_t band, float value);
    void SetBandAttack(uint32_t band, float value);
    void SetBandRelease(uint32_t band, float value);
    void SetBandFilterType(uint32_t band, int value);
    void SetBandDetector(uint32_t band, const viper::DynamicEqDetectorParams &detector);

private:
    struct BandParam {
        float frequency;
        float q;
        float target_gain_db;
        float threshold_db;
        float attack_ms;
        float release_ms;
        MultiBiquad::FilterType filter_type;
        viper::DynamicEqDetectorParams detector;
    };

    struct BandState {
        double envelope_l;
        double envelope_r;
        double smoothed_gain_db;
        float last_applied_gain_db;
        double attack_coeff;
        double release_coeff;
        bool valid;
        uint32_t detector_stages;
        std::array<MultiBiquad, 4> detector_l;
        std::array<MultiBiquad, 4> detector_r;
    };

    bool enable_;

    uint32_t sampling_rate_;
    uint32_t band_count_;

    std::array<BandParam, kMaxBands> params_;
    std::array<BandState, kMaxBands> state_;

    std::array<MultiBiquad, kMaxBands> apply_l_;
    std::array<MultiBiquad, kMaxBands> apply_r_;

    bool ValidApplicationFilter(uint32_t band) const;
    void RetuneBand(uint32_t band, bool tuning_changed);
    void ResetBand(uint32_t band);
    void RecalcAttackRelease(uint32_t band);
    void ConfigureApplicationFilter(uint32_t band, float gain_db);
};
