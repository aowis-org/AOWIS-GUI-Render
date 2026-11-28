#include "map/render/map_globe_benchmark_sequence.h"
#include <cstdlib>
#include <iostream>
#include <string>

static void check(bool condition)
{
    if (!condition)
    {
        std::cerr << "Globe benchmark sequence regression\n";
        std::exit(1);
    }
}

int main()
{
    using Sequence = MapGlobeBenchmarkSequence;
    using Action = Sequence::Action;
    Sequence seq;
    check(!seq.active() && seq.phaseProgress(0) < 0.0);
    seq.start(0);
    check(seq.active() && seq.floor() == 0.125);
    check(!seq.settling() && seq.phaseProgress(0) < 0.0);
    check(seq.update(1, true) == Action::None);
    check(seq.settling() && seq.phaseProgress(2501) == 0.5);
    check(seq.update(5000, true) == Action::None);
    check(seq.update(5001, true) == Action::BeginMeasurement);
    check(seq.measuring() && !seq.settling());
    check(seq.phaseProgress(5001) == 0.0);
    check(seq.phaseProgress(15001) == 0.5);
    check(!seq.advance(6000));
    check(seq.update(10000, false) == Action::None && !seq.measuring());
    check(!seq.settling() && seq.phaseProgress(10000) < 0.0);
    check(seq.update(10001, true) == Action::None);
    check(seq.update(15001, true) == Action::BeginMeasurement);
    check(seq.update(35000, true) == Action::None);
    check(seq.update(35001, true) == Action::FinishMeasurement);
    check(seq.phaseProgress(35001) == 1.0 && !seq.settling());
    check(seq.update(35002, true) == Action::None);
    check(seq.advance(35002) && seq.floor() == 0.25);
    check(seq.phaseProgress(35002) < 0.0);
    long long now = 35002;
    for (std::size_t i = 1; i < Sequence::Floors.size(); ++i)
    {
        check(seq.floor() == Sequence::Floors[i]);
        check(seq.update(++now, true) == Action::None);
        now += Sequence::WarmupMs;
        check(seq.update(now, true) == Action::BeginMeasurement);
        now += Sequence::MeasureMs;
        check(seq.update(now, true) == Action::FinishMeasurement);
        check(seq.advance(++now) == (i + 1 < Sequence::Floors.size()));
    }
    check(!seq.active());
    seq.start(now);
    check(seq.floor() == 0.125);
    check(seq.update(now + Sequence::CaseTimeoutMs, false) == Action::Timeout);
    seq.stop();
    check(seq.update(now + Sequence::CaseTimeoutMs + 1, true) == Action::None);
    seq.start(now, true);
    for (std::size_t i = 0; i < Sequence::ErrorThresholds.size(); ++i)
    {
        check(seq.errorMode() && seq.floor() == 0.125);
        check(seq.errorThreshold() == Sequence::ErrorThresholds[i]);
        check(seq.update(++now, true) == Action::None);
        now += Sequence::WarmupMs;
        check(seq.update(now, true) == Action::BeginMeasurement);
        now += Sequence::MeasureMs;
        check(seq.update(now, true) == Action::FinishMeasurement);
        check(seq.advance(++now) == (i + 1 < Sequence::ErrorThresholds.size()));
    }
    seq.start(now);
    check(!seq.errorMode() && seq.errorThreshold() == 0 && seq.floor() == 0.125);
    seq.start(now, Sequence::Mode::Combined);
    constexpr double errors[] = {0, 4, 0, 4};
    constexpr double caps[] = {0, 0, 32, 32};
    const std::string names[] = {"baseline", "sse", "adaptive", "combined"};
    for (std::size_t i = 0; i < Sequence::CombinedNames.size(); ++i)
    {
        check(seq.combinedMode() && !seq.errorMode() && seq.floor() == 0.125);
        check(seq.errorThreshold() == errors[i] && seq.adaptiveCap() == caps[i]);
        check(seq.combinedName() == names[i]);
        check(seq.update(++now, true) == Action::None);
        now += Sequence::WarmupMs;
        check(seq.update(now, true) == Action::BeginMeasurement);
        now += Sequence::MeasureMs;
        check(seq.update(now, true) == Action::FinishMeasurement);
        check(seq.advance(++now) == (i + 1 < Sequence::CombinedNames.size()));
    }
    check(!seq.active());
    seq.start(now, Sequence::Mode::Floor);
    check(!seq.combinedMode() && seq.adaptiveCap() == 0);
    seq.stop();
    return 0;
}
