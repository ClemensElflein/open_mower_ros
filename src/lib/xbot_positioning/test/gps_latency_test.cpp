#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <iostream>
#include <vector>

#include "GpsLatencyCompensator.hpp"
#include "xbot_positioning_core.h"

using xbot::positioning::GpsLatencyCompensator;
using xbot::positioning::xbot_positioning_core;

namespace {

constexpr int IMU_RATE = 100;
constexpr double OFFSET_X = 0.3;
constexpr double OFFSET_Y = 0.05;
constexpr double START_HEADING = 0.7;

struct Truth {
    double x, y, theta, vx, vr;
};

struct Drive {
    double vx, vr;
};

using Path = std::function<Drive(double t)>;

struct Errors {
    double position = 0.0;
    double heading = 0.0;
};

GpsLatencyCompensator::Vec2 antennaPosition(const Truth &t) {
    return {t.x + std::cos(t.theta) * OFFSET_X - std::sin(t.theta) * OFFSET_Y,
            t.y + std::sin(t.theta) * OFFSET_X + std::cos(t.theta) * OFFSET_Y};
}

GpsLatencyCompensator::Vec2 antennaVelocity(const Truth &t) {
    const double bx = t.vx - t.vr * OFFSET_Y, by = t.vr * OFFSET_X;
    return {std::cos(t.theta) * bx - std::sin(t.theta) * by, std::sin(t.theta) * bx + std::cos(t.theta) * by};
}

// Runs the filter like xbot_positioning.cpp does, with GPS data which is real_latency old.
// Returns the largest errors after the first 10 seconds.
Errors simulate(const Path &path, int gps_rate, double real_latency, double configured_latency) {
    xbot_positioning_core core;
    GpsLatencyCompensator compensator;
    core.setAntennaOffset(OFFSET_X, OFFSET_Y);
    compensator.setAntennaOffset(OFFSET_X, OFFSET_Y);
    compensator.setLatency(configured_latency);

    const double dt = 1.0 / IMU_RATE;
    const int delay = static_cast<int>(std::lround(real_latency * IMU_RATE));
    std::vector<Truth> truth{{0.0, 0.0, START_HEADING, 0.0, 0.0}};
    core.setState(0.0, 0.0, START_HEADING, 0.0, 0.0);

    Errors worst;
    for (int i = 1; i <= 60 * IMU_RATE; i++) {
        const double now = 1.7e9 + i * dt;
        const Drive d = path(i * dt);
        Truth t = truth.back();
        t.theta += d.vr * dt;
        t.x += std::cos(t.theta) * d.vx * dt;
        t.y += std::sin(t.theta) * d.vx * dt;
        t.vx = d.vx;
        t.vr = d.vr;
        truth.push_back(t);

        core.predict(d.vx, d.vr, dt);
        compensator.addMotion(now, d.vx, d.vr);
        core.updateSpeed(d.vx, d.vr, 0.01);

        if (i % (IMU_RATE / gps_rate) == 0 && i > delay) {
            const Truth &old = truth[i - delay];
            const auto p = compensator.compensatePosition(antennaPosition(old), now, core.getState().theta());
            core.updatePosition(p.x, p.y, 500.0);
            const auto measured = antennaVelocity(old);
            if (std::hypot(measured.x, measured.y) >= 0.01) {
                const auto v = compensator.compensateVelocity(measured, now, core.getState().theta());
                core.updateOrientation2(v.x, v.y, 10000.0);
            }
        }

        if (i > 10 * IMU_RATE) {
            const auto &s = core.getState();
            worst.position = std::max(worst.position, std::hypot(s.x_pos() - t.x, s.y_pos() - t.y));
            worst.heading = std::max(worst.heading, std::abs(s.theta() - t.theta));
        }
    }
    return worst;
}

Drive straight(double) {
    return {0.4, 0.0};
}

Drive circle(double) {
    return {0.4, 0.5};
}

// Mowing lines with a turn on the spot in between
Drive lines(double t) {
    return std::fmod(t, 8.0) < 6.0 ? Drive{0.4, 0.0} : Drive{0.0, M_PI / 2.0};
}

Drive forwardAndBack(double t) {
    return {std::fmod(t, 6.0) < 3.0 ? 0.4 : -0.4, 0.2};
}

}  // namespace

TEST(GpsLatency, DisabledPassesMeasurementsThrough) {
    GpsLatencyCompensator c;
    c.setLatency(0.0);
    c.addMotion(1.0, 0.5, 0.1);
    c.addMotion(2.0, 0.5, 0.1);
    const auto p = c.compensatePosition({1.0, 2.0}, 2.0, 0.3);
    EXPECT_EQ(p.x, 1.0);
    EXPECT_EQ(p.y, 2.0);
    const auto v = c.compensateVelocity({0.1, 0.2}, 2.0, 0.3);
    EXPECT_EQ(v.x, 0.1);
    EXPECT_EQ(v.y, 0.2);
}

TEST(GpsLatency, NoHistoryPassesMeasurementsThrough) {
    GpsLatencyCompensator c;
    c.setLatency(0.3);
    const auto p = c.compensatePosition({1.0, 2.0}, 2.0, 0.3);
    EXPECT_EQ(p.x, 1.0);
    EXPECT_EQ(p.y, 2.0);
}

TEST(GpsLatency, InterpolatesBetweenSamplesAndUsesMapHeading) {
    GpsLatencyCompensator c;
    c.setLatency(0.25);
    for (int i = 0; i <= 10; i++) c.addMotion(i * 0.1, 0.4, 0.0);
    // Heading north in the map, so the 0.25 s of motion must be added to y
    const auto p = c.compensatePosition({1.0, 2.0}, 1.0, M_PI / 2.0);
    EXPECT_NEAR(p.x, 1.0, 1e-9);
    EXPECT_NEAR(p.y, 2.1, 1e-9);
}

TEST(GpsLatency, ClockJumpBackDropsHistory) {
    GpsLatencyCompensator c;
    c.setLatency(0.3);
    for (int i = 0; i <= 10; i++) c.addMotion(100.0 + i * 0.1, 0.4, 0.0);
    c.addMotion(50.0, 0.4, 0.0);
    const auto p = c.compensatePosition({1.0, 2.0}, 50.0, 0.0);
    EXPECT_NEAR(p.x, 1.0, 1e-9);
    EXPECT_NEAR(p.y, 2.0, 1e-9);
}

struct Case {
    const char *name;
    Path path;
};

TEST(GpsLatency, FilterFollowsTruthWithDelayedGps) {
    const std::vector<Case> cases{
        {"straight", straight}, {"circle", circle}, {"lines", lines}, {"forward and back", forwardAndBack}};
    struct Receiver {
        int rate;
        double latency;
    };
    for (const Receiver r : {Receiver{10, 0.1}, Receiver{1, 0.32}}) {
        for (const auto &c : cases) {
            const Errors without = simulate(c.path, r.rate, r.latency, 0.0);
            const Errors with = simulate(c.path, r.rate, r.latency, r.latency);
            const Errors no_delay = simulate(c.path, r.rate, 0.0, 0.0);
            std::cout << c.name << ", " << r.rate << " Hz, " << r.latency << " s: position error " << without.position
                      << " -> " << with.position << " m, heading error " << without.heading << " -> " << with.heading
                      << " rad" << std::endl;
            EXPECT_GT(without.position, 0.02) << c.name;
            // The filter should be as good as with a GPS without any delay
            EXPECT_LT(with.position, no_delay.position + 0.0005) << c.name;
            EXPECT_LT(with.heading, no_delay.heading + 0.0005) << c.name;
        }
    }
}

int main(int argc, char **argv) {
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
