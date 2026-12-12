//
// Created by Clemens Elflein on 27.10.22.
// Copyright (c) 2022 Clemens Elflein. All rights reserved.
//

#ifndef SRC_XBOT_POSITIONING_CORE_H
#define SRC_XBOT_POSITIONING_CORE_H

#include "SystemModel.hpp"
#include "PositionMeasurementModel.hpp"
#include "OrientationMeasurementModel.hpp"
#include "OrientationMeasurementModel2.hpp"
#include "SpeedMeasurementModel.hpp"

#include <kalman/ExtendedKalmanFilter.hpp>
#include <kalman/UnscentedKalmanFilter.hpp>


namespace xbot {
    namespace positioning {
        typedef double T;

        typedef xbot::positioning::State<T> StateT;
        typedef xbot::positioning::Control<T> ControlT;
        typedef xbot::positioning::SystemModel<T> SystemModelT;

        typedef xbot::positioning::PositionMeasurement<T> PositionMeasurementT;
        typedef xbot::positioning::OrientationMeasurement<T> OrientationMeasurementT;
        typedef xbot::positioning::OrientationMeasurement2<T> OrientationMeasurementT2;
        typedef xbot::positioning::SpeedMeasurement<T> SpeedMeasurementT;
        typedef xbot::positioning::PositionMeasurementModel<T> PositionModelT;
        typedef xbot::positioning::OrientationMeasurementModel<T> OrientationModelT;
        typedef xbot::positioning::OrientationMeasurementModel2<T> OrientationModelT2;
        typedef xbot::positioning::SpeedMeasurementModel<T> SpeedModelT;

        class xbot_positioning_core {



        public:
            /// Initialize the EKF at rest at the origin with identity covariance.
            xbot_positioning_core();

            /// Advance the estimate by dt seconds using forward speed in m/s and yaw rate in rad/s.
            const StateT &predict(double vx, double vr, double dt);
            /// Fuse antenna position in metres using the same variance on both map axes.
            const StateT &updatePosition(double x, double y, double covariance = 500.0);
            /// Fuse unwrapped yaw in radians with its angular variance.
            const StateT &updateOrientation(double theta, double covariance);
            /// Correct heading from map-frame antenna velocity with equal variance on both axes.
            const StateT &updateOrientation2(double vx, double vy, double covariance);
            /// Fuse speed and yaw rate using the model's covariance. The covariance argument is ignored.
            const StateT &updateSpeed(double vx, double vr, double covariance);
            /// Borrow the filter's current five-component state.
            const StateT &getState();
            /// Reset the filter to the supplied pose and rates with identity covariance.
            void setState(double px, double py, double theta, double vx, double vr);
            /// Borrow the covariance of the current EKF estimate.
            const Kalman::Covariance<StateT> &getCovariance();
            /// Set the body-frame antenna offset in metres for position and velocity observations.
            void setAntennaOffset(double offset_x, double offset_y);

        public:
            Kalman::ExtendedKalmanFilter<StateT> ekf{};
            SystemModelT sys{};
            PositionModelT pm{};
            OrientationModelT om{};
            OrientationModelT2 om2{};
            SpeedModelT sm{};

            ControlT u{};
            PositionMeasurementT pos_m{};
            OrientationMeasurementT orient_m{};
            OrientationMeasurementT2 orient_m2{};
            SpeedMeasurementT speed_m{};
        };
    }
}

#endif //SRC_XBOT_POSITIONING_CORE_H
