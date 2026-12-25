#ifndef XBOT_POSITIONING_GPS_LATENCY_COMPENSATOR_HPP
#define XBOT_POSITIONING_GPS_LATENCY_COMPENSATOR_HPP

#include <cmath>
#include <deque>

namespace xbot {
    namespace positioning {

/**
 * @brief Moves delayed GPS measurements forward to the time of the filter state.
 *
 * A GPS receiver needs some time to compute and transmit a fix, so the position it
 * reports is where the antenna was, not where it is. This class keeps a short history
 * of the dead reckoned motion (the same inputs the filter predicts with) and adds the
 * motion since the measurement was taken.
 *
 * The history lives in its own dead reckoning frame and only differences are used, so
 * it stays valid when the filter state is corrected or reset.
 */
        class GpsLatencyCompensator {
        public:
            struct Vec2 {
                double x;
                double y;
            };

            //! @param latency Age of a GPS measurement on arrival in seconds, 0 disables the compensation
            void setLatency(double latency) {
                latency_ = latency;
                history_.clear();
            }

            void setAntennaOffset(double offset_x, double offset_y) {
                offset_x_ = offset_x;
                offset_y_ = offset_y;
            }

            /**
             * @brief Record a prediction step. Call this with the inputs of each filter prediction.
             *
             * @param stamp Time the prediction step ends (seconds)
             * @param vx Forward speed during the step
             * @param vr Angular rate during the step
             */
            void addMotion(double stamp, double vx, double vr) {
                if (latency_ <= 0.0) return;

                // Time jumped back (e.g. clock adjusted), the old samples are meaningless now.
                if (!history_.empty() && stamp < history_.back().stamp) history_.clear();

                Sample s{stamp, 0.0, 0.0, 0.0, vx, vr};
                if (!history_.empty()) {
                    // Same integration as SystemModel::f()
                    const Sample &last = history_.back();
                    const double dt = stamp - last.stamp;
                    s.theta = last.theta + vr * dt;
                    s.x = last.x + std::cos(s.theta) * vx * dt;
                    s.y = last.y + std::sin(s.theta) * vx * dt;
                }
                history_.push_back(s);

                // Extra second, because the measurement can arrive a bit after its stamp.
                while (history_.size() > 2 && history_[1].stamp < stamp - latency_ - 1.0) history_.pop_front();
            }

            /**
             * @brief Antenna position now, given the delayed antenna position.
             *
             * @param received Time the measurement was received (seconds)
             * @param theta Current heading of the filter
             */
            Vec2 compensatePosition(const Vec2 &measured, double received, double theta) const {
                if (!active()) return measured;

                const Sample &now = history_.back();
                const Sample then = sampleAt(received - latency_);

                // Motion of the center of rotation, turned from the dead reckoning into the map frame
                const Vec2 center = rotate({now.x - then.x, now.y - then.y}, theta - now.theta);
                // Motion of the antenna around the center of rotation
                const Vec2 arm_now = rotate({offset_x_, offset_y_}, theta);
                const Vec2 arm_then = rotate({offset_x_, offset_y_}, theta - (now.theta - then.theta));

                return {measured.x + center.x + arm_now.x - arm_then.x, measured.y + center.y + arm_now.y - arm_then.y};
            }

            /**
             * @brief Antenna velocity now, given the delayed antenna velocity.
             *
             * @param received Time the measurement was received (seconds)
             * @param theta Current heading of the filter
             */
            Vec2 compensateVelocity(const Vec2 &measured, double received, double theta) const {
                if (!active()) return measured;

                const Sample &now = history_.back();
                const Sample then = sampleAt(received - latency_);

                // Turn the measurement by the heading change, then add the change in (body frame) antenna velocity.
                const Vec2 turned = rotate(measured, now.theta - then.theta);
                const Vec2 body_now = antennaVelocity(now);
                const Vec2 body_then = antennaVelocity(then);
                const Vec2 change = rotate({body_now.x - body_then.x, body_now.y - body_then.y}, theta);

                return {turned.x + change.x, turned.y + change.y};
            }

        private:
            struct Sample {
                double stamp;
                // Dead reckoned pose at stamp
                double x, y, theta;
                // Speeds during the step which ended at stamp
                double vx, vr;
            };

            bool active() const {
                return latency_ > 0.0 && !history_.empty();
            }

            static Vec2 rotate(const Vec2 &v, double angle) {
                const double c = std::cos(angle), s = std::sin(angle);
                return {c * v.x - s * v.y, s * v.x + c * v.y};
            }

            Vec2 antennaVelocity(const Sample &s) const {
                return {s.vx - s.vr * offset_y_, s.vr * offset_x_};
            }

            //! Interpolated sample, limited to the recorded time span
            Sample sampleAt(double stamp) const {
                if (stamp >= history_.back().stamp) return history_.back();

                for (size_t i = history_.size() - 1; i > 0; i--) {
                    const Sample &a = history_[i - 1];
                    if (a.stamp > stamp) continue;

                    Sample s = history_[i];
                    const double f = (stamp - a.stamp) / (s.stamp - a.stamp);
                    s.stamp = stamp;
                    s.x = a.x + f * (s.x - a.x);
                    s.y = a.y + f * (s.y - a.y);
                    s.theta = a.theta + f * (s.theta - a.theta);
                    return s;
                }
                return history_.front();
            }

            double latency_ = 0.0;
            double offset_x_ = 0.0;
            double offset_y_ = 0.0;
            std::deque<Sample> history_;
        };

    }
}

#endif  // XBOT_POSITIONING_GPS_LATENCY_COMPENSATOR_HPP
