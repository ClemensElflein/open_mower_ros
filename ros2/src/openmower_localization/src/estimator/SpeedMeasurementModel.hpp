#ifndef KALMAN_EXAMPLES_ROBOT1_SPEEDEASUREMENTMODEL_HPP_
#define KALMAN_EXAMPLES_ROBOT1_SPEEDEASUREMENTMODEL_HPP_

#include <kalman/LinearizedMeasurementModel.hpp>
#include "SystemModel.hpp"

namespace xbot
{
namespace positioning
{

/// Forward speed and yaw rate measured in the body frame.
template<typename T>
class SpeedMeasurement : public Kalman::Vector<T, 2>
{
public:
    /// Provide Eigen construction and assignment for the paired rates.
    KALMAN_VECTOR(SpeedMeasurement, T, 2)

    /// Index of the forward speed observation.
    static constexpr size_t VX = 0;
    /// Index of the yaw rate observation.
    static constexpr size_t VR = 1;
    
    /// Read measured forward speed in metres per second.
    T vx()       const { return (*this)[ VX ]; }
    /// Read measured yaw rate in radians per second.
    T vr()       const { return (*this)[ VR ]; }
    
    /// Access the forward speed for a filter update.
    T& vx()      { return (*this)[ VX ]; }
    /// Access the yaw rate for a filter update.
    T& vr()      { return (*this)[ VR ]; }
};

/// Direct observation of the two velocity components in the planar state.
template<typename T, template<class> class CovarianceBase = Kalman::StandardBase>
class SpeedMeasurementModel : public Kalman::LinearizedMeasurementModel<State<T>, SpeedMeasurement<T>, CovarianceBase>
{
public:
    typedef  xbot::positioning::State<T> S;
    
    typedef  xbot::positioning::SpeedMeasurement<T> M;
    
    /// Select the velocity states and pass measurement noise through unchanged.
    SpeedMeasurementModel()
    {
        this->V.setIdentity();


        this->H.setZero();
        this->H(M::VX, S::VX) = 1;
        this->H(M::VR, S::VR) = 1;
    }
    
    /// Predict the forward speed and yaw rate readings from the current state.
    M h(const S& x) const
    {
        M measurement;

        measurement.vx() = x.vx();
        measurement.vr() = x.vr();

        return measurement;
    }


protected:

    /// Keep the constant linear measurement Jacobians for every state.
    void updateJacobians( const S& x )
    {
    }
};

} // namespace positioning
} // namespace xbot

#endif