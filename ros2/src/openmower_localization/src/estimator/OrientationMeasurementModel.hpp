#ifndef KALMAN_EXAMPLES_ROBOT1_ORIENTATIONMEASUREMENTMODEL_HPP_
#define KALMAN_EXAMPLES_ROBOT1_ORIENTATIONMEASUREMENTMODEL_HPP_

#include <kalman/LinearizedMeasurementModel.hpp>
#include "SystemModel.hpp"

namespace xbot
{
    namespace positioning
    {

/// Direct yaw observation in radians.
template<typename T>
class OrientationMeasurement : public Kalman::Vector<T, 1>
{
public:
    /// Provide Eigen construction and assignment for the one-component observation.
    KALMAN_VECTOR(OrientationMeasurement, T, 1)
    
    /// Index of the measured yaw.
    static constexpr size_t THETA = 0;
    
    /// Read the measured yaw in radians.
    T theta()  const { return (*this)[ THETA ]; }
    /// Access the yaw component for a filter update.
    T& theta() { return (*this)[ THETA ]; }
};

/// Linear observation model for a direct measurement of the robot's yaw.
template<typename T, template<class> class CovarianceBase = Kalman::StandardBase>
class OrientationMeasurementModel : public Kalman::LinearizedMeasurementModel<State<T>, OrientationMeasurement<T>, CovarianceBase>
{
public:
    typedef xbot::positioning::State<T> S;
    
    typedef  xbot::positioning::OrientationMeasurement<T> M;
    
    /// Select the yaw state and pass measurement noise through unchanged.
    OrientationMeasurementModel()
    {
        this->H.setZero();
        this->V.setIdentity();

        this->H( M::THETA, S::THETA ) = 1;
    }
    
    /// Predict measured yaw directly from the estimated heading.
    M h(const S& x) const
    {
        M measurement;
        
        measurement.theta() = x.theta();

        
        return measurement;
    }
};

} // namespace positioning
} // namespace xbot

#endif
