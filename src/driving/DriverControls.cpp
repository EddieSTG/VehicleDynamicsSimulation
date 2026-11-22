#include "driving/DriverControls.h"

#include <algorithm>

namespace driving
{
    namespace
    {

        // Rates are in units per second, so a value of 2.5 means the pedal takes 0.4 s to go fully down.
        constexpr double kThrottleRise = 2.5;
        constexpr double kThrottleFall = 5.0;
        constexpr double kBrakeRise = 4.0;
        constexpr double kBrakeFall = 6.0;
        constexpr double kSteerTurnIn = 1.8;
        constexpr double kSteerReturn = 3.0;

        // Turns a held key into a number: 1.0 when held, 0.0 when released.
        double asNumber(bool held)
        {
            if (held)
            {
                return 1.0;
            }
            return 0.0;
        }

    } // namespace

    double approach(double current, double target, double maxChange)
    {
        if (current < target)
        {
            return std::min(current + maxChange, target);
        }
        return std::max(current - maxChange, target);
    }

    void DriverControls::update(const KeyState &keys, double dt)
    {
        const double throttleTarget = asNumber(keys.throttle);
        double throttleRate = kThrottleFall;
        if (throttleTarget > throttle_)
        {
            throttleRate = kThrottleRise;
        }
        throttle_ = approach(throttle_, throttleTarget, throttleRate * dt);

        const double brakeTarget = asNumber(keys.brake);
        double brakeRate = kBrakeFall;
        if (brakeTarget > brake_)
        {
            brakeRate = kBrakeRise;
        }
        brake_ = approach(brake_, brakeTarget, brakeRate * dt);

        // Holding both steering keys cancels out, so the target is zero.
        const double steerTarget = asNumber(keys.steerLeft) - asNumber(keys.steerRight);
        double steerRate = kSteerReturn;
        if (steerTarget != 0.0)
        {
            steerRate = kSteerTurnIn;
        }
        steer_ = approach(steer_, steerTarget, steerRate * dt);
    }

    void DriverControls::reset()
    {
        throttle_ = 0.0;
        brake_ = 0.0;
        steer_ = 0.0;
    }

    vehicle::DriverInput DriverControls::input() const
    {
        vehicle::DriverInput in;
        in.throttle = throttle_;
        in.brake = brake_;
        in.steer = steer_;
        return in;
    }

} // namespace driving
