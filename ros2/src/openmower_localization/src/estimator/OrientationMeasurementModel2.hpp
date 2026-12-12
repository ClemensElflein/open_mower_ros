#ifndef KALMAN_EXAMPLES_ROBOT1_ORIENTATIONMEASUREMENTMODEL2_HPP_
#define KALMAN_EXAMPLES_ROBOT1_ORIENTATIONMEASUREMENTMODEL2_HPP_

#include <kalman/LinearizedMeasurementModel.hpp>
#include "SystemModel.hpp"

namespace xbot
{
    namespace positioning
    {

/// Antenna velocity in the two horizontal map axes, in metres per second.
template<typename T>
class OrientationMeasurement2 : public Kalman::Vector<T, 2>
{
public:
    /// Provide Eigen construction and assignment for a velocity pair.
    KALMAN_VECTOR(OrientationMeasurement2, T, 2)
    
    /// Index of the map X velocity component.
    static constexpr size_t VX = 0;
    /// Index of the map Y velocity component.
    static constexpr size_t VY = 1;

    /// Read antenna velocity along map X.
    T vx()  const { return (*this)[ VX ]; }
    /// Access the measured X velocity for a filter update.
    T& vx() { return (*this)[ VX ]; }
    /// Read antenna velocity along map Y.
    T vy()  const { return (*this)[ VY ]; }
    /// Access the measured Y velocity for a filter update.
    T& vy() { return (*this)[ VY ]; }

};

/// Observe heading through the antenna's planar velocity, including motion about the robot centre.
template<typename T, template<class> class CovarianceBase = Kalman::StandardBase>
class OrientationMeasurementModel2 : public Kalman::LinearizedMeasurementModel<State<T>, OrientationMeasurement2<T>, CovarianceBase>
{
public:
    typedef xbot::positioning::State<T> S;
    
    typedef  xbot::positioning::OrientationMeasurement2<T> M;
    
    /// Initialize the state and noise Jacobians before the first velocity update.
    OrientationMeasurementModel2()
    {
        this->H.setIdentity();
        this->V.setIdentity();
    }
    
    /// Rotate forward motion and the antenna's tangential velocity into the map frame.
    M h(const S& x) const
    {
        M measurement;
        
        measurement.vx() = x.vx() * std::cos(x.theta()) - (std::sin(x.theta()) * antenna_offset_x * x.vr()) - (std::cos(x.theta()) * antenna_offset_y * x.vr());
        measurement.vy() = x.vx() * std::sin(x.theta()) + (std::cos(x.theta()) * antenna_offset_x * x.vr()) - (std::sin(x.theta()) * antenna_offset_y * x.vr());

        return measurement;
    }

        /// Linearize both antenna velocity components with respect to heading only.
        void updateJacobians( const S& x )
        {
            this->H.setZero();

            this->H( M::VX, S::THETA ) = -x.vx() * std::sin(x.theta()) - antenna_offset_x * x.vr() * std::cos(x.theta()) + std::sin(x.theta()) *antenna_offset_y *x.vr();
            this->H( M::VY, S::THETA ) = x.vx() * std::cos(x.theta())  - antenna_offset_x * x.vr() * std::sin(x.theta()) - std::cos(x.theta()) * antenna_offset_y * x.vr();
        }


    double antenna_offset_x = 0;
    double antenna_offset_y = 0;
};

} // namespace positioning
} // namespace xbot

#endif