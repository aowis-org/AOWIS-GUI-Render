#ifndef MAP_GLOBE_BENCHMARK_SEQUENCE_H
#define MAP_GLOBE_BENCHMARK_SEQUENCE_H

#include <algorithm>
#include <array>
#include <cstddef>

// Pure fixed-camera benchmark scheduling. Times are monotonic milliseconds.
// A quiet streak is required both before and throughout measurement.
class MapGlobeBenchmarkSequence
{
public:
    static constexpr std::array<double, 4> Floors{0.125, 0.25, 0.5, 1.0};
    static constexpr std::array<double, 4> ErrorThresholds{0.0, 8.0, 4.0, 2.0};
    static constexpr long long WarmupMs = 5000;
    static constexpr long long MeasureMs = 20000;
    static constexpr long long CaseTimeoutMs = 300000;
    enum class Action { None, BeginMeasurement, FinishMeasurement, Timeout };
    enum class Mode { Floor, TerrainError, Combined };
    static constexpr double CombinedErrorPx = 4.0;
    static constexpr double CombinedAdaptiveCapM = 32.0;
    static constexpr std::array<const char *, 4> CombinedNames{
        "baseline", "sse", "adaptive", "combined"};

    void start(long long now, bool terrain_error = false)
    {
        this->start(now, terrain_error ? Mode::TerrainError : Mode::Floor);
    }
    void start(long long now, Mode mode)
    {
        this->mode_ = mode;
        this->index_ = 0;
        this->active_ = true;
        this->resetCase(now);
    }
    void stop() { active_ = false; }
    bool active() const { return active_; }
    bool measuring() const { return measuring_; }
    bool errorMode() const { return this->mode_ == Mode::TerrainError; }
    bool combinedMode() const { return this->mode_ == Mode::Combined; }
    double floor() const { return this->mode_ == Mode::Floor ? Floors[this->index_] : Floors[0]; }
    double errorThreshold() const
    {
        if (this->combinedMode())
            return this->index_ % 2 != 0 ? CombinedErrorPx : 0.0;
        return this->errorMode() ? ErrorThresholds[this->index_] : 0.0;
    }
    double adaptiveCap() const { return this->combinedMode() && this->index_ >= 2 ? CombinedAdaptiveCapM : 0.0; }
    const char *combinedName() const { return CombinedNames[this->index_]; }
    std::size_t index() const { return index_; }
    bool settling() const { return active_ && !measuring_ && !finished_ && quiet_since_ >= 0; }
    // Progress of the current quiet/measurement window; -1 while waiting.
    double phaseProgress(long long now) const
    {
        if (!active_) return -1.0;
        if (finished_) return 1.0;
        if (measuring_)
            return std::clamp(double(now - measurement_started_) / MeasureMs, 0.0, 1.0);
        if (quiet_since_ >= 0)
            return std::clamp(double(now - quiet_since_) / WarmupMs, 0.0, 1.0);
        return -1.0;
    }

    Action update(long long now, bool quiet)
    {
        if (!active_ || finished_)
            return Action::None;
        if (now - case_started_ >= CaseTimeoutMs)
            return Action::Timeout;
        if (!quiet)
        {
            quiet_since_ = -1;
            measuring_ = false;
            return Action::None;
        }
        if (quiet_since_ < 0)
            quiet_since_ = now;
        if (!measuring_ && now - quiet_since_ >= WarmupMs)
        {
            measuring_ = true;
            measurement_started_ = now;
            return Action::BeginMeasurement;
        }
        if (measuring_ && now - measurement_started_ >= MeasureMs)
        {
            finished_ = true;
            measuring_ = false;
            return Action::FinishMeasurement;
        }
        return Action::None;
    }

    // Only after the screenshot frame has actually been submitted.
    bool advance(long long now)
    {
        if (!active_ || !finished_)
            return false;
        if (index_ + 1 == Floors.size())
        {
            stop();
            return false;
        }
        ++index_;
        resetCase(now);
        return true;
    }

private:
    void resetCase(long long now)
    {
        case_started_ = now;
        quiet_since_ = -1;
        measurement_started_ = 0;
        measuring_ = false;
        finished_ = false;
    }
    std::size_t index_ = 0;
    Mode mode_ = Mode::Floor;
    bool active_ = false;
    bool measuring_ = false;
    bool finished_ = false;
    long long case_started_ = 0;
    long long quiet_since_ = -1;
    long long measurement_started_ = 0;
};

#endif
