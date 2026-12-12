//
// Created by Clemens Elflein on 27.10.22.
// Copyright (c) 2022 Clemens Elflein. All rights reserved.
//

#ifndef SRC_SYSTEMMODEL_HPP
#define SRC_SYSTEMMODEL_HPP

#include <kalman/LinearizedSystemModel.hpp>

namespace xbot {
    namespace positioning {

        /// Planar pose in the map frame, forward speed and yaw rate.
        template<typename T>
        class State : public Kalman::Vector<T, 5> {
        public:
            /// Provide Eigen construction and assignment for the five state components.
            KALMAN_VECTOR(State, T,
            5)

            /// Index of the map X coordinate.
            static constexpr size_t X = 0;
            /// Index of the map Y coordinate.
            static constexpr size_t Y = 1;
            /// Index of the estimated yaw.
            static constexpr size_t THETA = 2;
            /// Index of the body-frame forward speed.
            static constexpr size_t VX = 3;
            /// Index of the yaw rate.
            static constexpr size_t VR = 4;


            /// Read map X in metres.
            T x_pos() const { return (*this)[X]; }

            /// Read map Y in metres.
            T y_pos() const { return (*this)[Y]; }

            /// Read unwrapped yaw in radians.
            T theta() const { return (*this)[THETA]; }
            /// Read forward speed in metres per second.
            T vx() const { return (*this)[VX]; }
            /// Read yaw rate in radians per second.
            T vr() const { return (*this)[VR]; }

            /// Access the estimated map X coordinate.
            T &x_pos() { return (*this)[X]; }

            /// Access the estimated map Y coordinate.
            T &y_pos() { return (*this)[Y]; }

            /// Access the estimated unwrapped yaw.
            T &theta() { return (*this)[THETA]; }
            /// Access the estimated forward speed.
            T &vx() { return (*this)[VX]; }
            /// Access the estimated yaw rate.
            T &vr() { return (*this)[VR]; }

        };

        /// Body-frame motion inputs held constant over one prediction interval.
        template<typename T>
        class Control : public Kalman::Vector<T, 2> {
        public:
            /// Provide Eigen construction and assignment for the two motion inputs.
            KALMAN_VECTOR(Control, T,
            2)

            /// Index of the forward speed input.
            static constexpr size_t V = 0;
            /// Index of the yaw rate input.
            static constexpr size_t DTHETA = 1;

            /// Read forward speed in metres per second.
            T v() const { return (*this)[V]; }

            /// Read yaw rate in radians per second.
            T dtheta() const { return (*this)[DTHETA]; }

            /// Set or adjust the forward speed used for prediction.
            T &v() { return (*this)[V]; }

            /// Set or adjust the yaw rate used for prediction.
            T &dtheta() { return (*this)[DTHETA]; }
        };

        /// Planar motion model that updates heading before integrating translation.
        template<typename T, template<class> class CovarianceBase = Kalman::StandardBase>
        class SystemModel : public Kalman::LinearizedSystemModel<State<T>, Control<T>, CovarianceBase> {
        public:
            typedef xbot::positioning::State <T> S;

            typedef xbot::positioning::Control <T> C;

            /// Set the prediction interval in seconds.
            void setDt(double dt) {
                this->dt = dt;
            }

            /// Propagate pose with the supplied rates while retaining both estimated velocity states.
            S f(const S &x, const C &u) const {
                S x_;

                auto newOrientation = x.theta() + u.dtheta() * dt;

                x_.theta() = newOrientation;

                x_.x() = x.x() + std::cos(newOrientation) * u.v() * dt;
                x_.y() = x.y() + std::sin(newOrientation) * u.v() * dt;

                x_.vx() = x.vx();
                x_.vr() = x.vr();
                return x_;
            }

        protected:
            double dt = 0;
            /// Linearize translation at the predicted heading and apply additive state noise.
            void updateJacobians(const S &x, const C &u) {
                this->F.setZero();

                this->F(S::X, S::X) = 1;
                this->F(S::X, S::THETA) = -std::sin(x.theta() + u.dtheta() * dt) * u.v() * dt;

                this->F(S::Y, S::Y) = 1;
                this->F(S::Y, S::THETA) = std::cos(x.theta() + u.dtheta() * dt) * u.v() * dt;

                this->F(S::THETA, S::THETA) = 1;

                this->F(S::VX, S::VX) = 1;
                this->F(S::VR, S::VR) = 1;


                this->W.setIdentity();
            }
        };

    } // namespace positioning
}

#endif //SRC_SYSTEMMODEL_HPP
