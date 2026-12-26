#pragma once
#include <cstddef>
#include <algorithm>
#include <cmath>

namespace fieldguard {

// Running Median Filter (default 5-tap) for rejecting optical PPG spikes & motion artifacts
template <typename T, size_t N = 5>
class RunningMedianFilter {
public:
    static_assert(N % 2 == 1, "Median filter window size must be odd");

    RunningMedianFilter() : count_(0), head_(0) {}

    T update(T sample) {
        buffer_[head_] = sample;
        head_ = (head_ + 1) % N;
        if (count_ < N) count_++;

        T sorted[N];
        for (size_t i = 0; i < count_; i++) sorted[i] = buffer_[i];
        std::sort(sorted, sorted + count_);

        return sorted[count_ / 2];
    }

    void reset() {
        count_ = 0;
        head_ = 0;
    }

    size_t count() const { return count_; }

private:
    T buffer_[N] = {0};
    size_t count_ = 0;
    size_t head_ = 0;
};

// Exponentially Weighted Moving Average (EWMA) Filter for skin temperature trend smoothing
class EwmaFilter {
public:
    explicit EwmaFilter(float alpha = 0.25f)
        : alpha_(alpha), initialized_(false), value_(0.0f) {}

    float update(float sample) {
        if (!initialized_) {
            value_ = sample;
            initialized_ = true;
        } else {
            value_ = alpha_ * sample + (1.0f - alpha_) * value_;
        }
        return value_;
    }

    float value() const { return value_; }
    bool isInitialized() const { return initialized_; }
    void reset() { initialized_ = false; value_ = 0.0f; }

private:
    float alpha_;
    bool initialized_;
    float value_;
};

}  // namespace fieldguard
