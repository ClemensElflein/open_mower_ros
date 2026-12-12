#ifndef KALMAN_EXAMPLES_ROBOT1_POSITIONMEASUREMENTMODEL_HPP_
#define KALMAN_EXAMPLES_ROBOT1_POSITIONMEASUREMENTMODEL_HPP_

#include <kalman/LinearizedMeasurementModel.hpp>
#include "SystemModel.hpp"

namespace xbot
{
namespace positioning
{

/// Planar GNSS antenna position in map coordinates.
template<typename T>
class PositionMeasurement : public Kalman::Vector<T, 2>
{
public:
    /// Provide Eigen construction and assignment for a coordinate pair.
    KALMAN_VECTOR(PositionMeasurement, T, 2)
    
    /// Index of the antenna's map X coordinate.
    static constexpr size_t X = 0;
    
    /// Index of the antenna's map Y coordinate.
    static constexpr size_t Y = 1;
    
    /// Read the antenna's map X coordinate in metres.
    T x_pos()       const { return (*this)[ X ]; }
    /// Read the antenna's map Y coordinate in metres.
    T y_pos()       const { return (*this)[ Y ]; }
    
    /// Access the measured X coordinate for a filter update.
    T& x_pos()      { return (*this)[ X ]; }
    /// Access the measured Y coordinate for a filter update.
    T& y_pos()      { return (*this)[ Y ]; }
};

/// Predict the position of a GNSS antenna mounted at a fixed offset from the robot centre.
template<typename T, template<class> class CovarianceBase = Kalman::StandardBase>
class PositionMeasurementModel : public Kalman::LinearizedMeasurementModel<State<T>, PositionMeasurement<T>, CovarianceBase>
{
public:
    typedef  xbot::positioning::State<T> S;
    
    typedef  xbot::positioning::PositionMeasurement<T> M;
    
    /// Apply measurement noise directly to the two observed coordinates.
    PositionMeasurementModel()
    {
        this->V.setIdentity();
    }
    
    /// Rotate the body-frame antenna offset by yaw and add it to the estimated position.
    M h(const S& x) const
    {
        M measurement;

        measurement.x_pos() = x.x_pos() + std::cos(x.theta()) * antenna_offset_x - std::sin(x.theta()) * antenna_offset_y;
        measurement.y_pos() = x.y_pos() + std::sin(x.theta()) * antenna_offset_x + std::cos(x.theta()) * antenna_offset_y;

        return measurement;
    }

    double antenna_offset_x = 0;
    double antenna_offset_y = 0;

protected:

    /// Approximate position sensitivity with the X and Y terms only, holding the offset rotation fixed.
    void updateJacobians( const S& x )
    {
      this->H.setIdentity();
    }
};

} // namespace positioning
} // namespace xbot

#endif
