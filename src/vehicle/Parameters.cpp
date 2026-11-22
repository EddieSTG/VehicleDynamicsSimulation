#include "vehicle/Parameters.h"

#include <cmath>
#include <stdexcept>
#include <string>

namespace vehicle
{
    namespace
    {

        void requirePositive(double value, const char *name)
        {
            if (!std::isfinite(value) || value <= 0.0)
            {
                throw std::invalid_argument(std::string(name) + " must be a finite number greater than zero");
            }
        }

        void requireNonNegative(double value, const char *name)
        {
            if (!std::isfinite(value) || value < 0.0)
            {
                throw std::invalid_argument(std::string(name) + " must be a finite number of zero or more");
            }
        }

        void requireFraction(double value, const char *name)
        {
            if (!std::isfinite(value) || value < 0.0 || value > 1.0)
            {
                throw std::invalid_argument(std::string(name) + " must be between 0 and 1");
            }
        }

        // Checks one axle, and that the explicit timestep is inside the RK4 stability limit for its
        // fastest vertical mode: ω_max = sqrt((ks + kt) / mu), and h · ω_max must stay below 2.8.
        void validateAxle(const AxleParams &axle, double timeStep, const char *label)
        {
            const std::string prefix = std::string(label) + ".";
            requirePositive(axle.springStiffness, (prefix + "springStiffness").c_str());
            requireNonNegative(axle.damperCoefficient, (prefix + "damperCoefficient").c_str());
            requirePositive(axle.freeLength, (prefix + "freeLength").c_str());
            requirePositive(axle.unsprungMass, (prefix + "unsprungMass").c_str());
            requirePositive(axle.tyreStiffness, (prefix + "tyreStiffness").c_str());
            requireNonNegative(axle.tyreDamping, (prefix + "tyreDamping").c_str());
            requirePositive(axle.cornerStiffness, (prefix + "cornerStiffness").c_str());
            requirePositive(axle.slipStiffness, (prefix + "slipStiffness").c_str());
            requirePositive(axle.wheelRadius, (prefix + "wheelRadius").c_str());
            requirePositive(axle.wheelInertia, (prefix + "wheelInertia").c_str());

            const double fastestMode = std::sqrt((axle.springStiffness + axle.tyreStiffness) / axle.unsprungMass);
            if (timeStep * fastestMode > 2.8)
            {
                throw std::invalid_argument(std::string(label) + " wheel mode is too stiff for timeStep: reduce the timeStep or soften the axle");
            }
            // Wheel spin: the slip stiffness acts on the wheel through R², so its rate is Cκ·R²/Iw.
            const double spinRate = axle.slipStiffness * axle.wheelRadius * axle.wheelRadius / axle.wheelInertia;
            if (timeStep * spinRate > 2.8)
            {
                throw std::invalid_argument(std::string(label) + " wheel spin is too stiff for timeStep: reduce the timeStep or the slipStiffness");
            }
        }

    } // namespace

    double engineTorque(const Powertrain &powertrain, double rpm)
    {
        const auto &curve = powertrain.torqueCurve;
        if (rpm >= powertrain.redlineRpm || rpm < 0.0)
        {
            return 0.0;
        }
        if (rpm <= curve.front().rpm)
        {
            return curve.front().torque;
        }
        for (std::size_t i = 1; i < curve.size(); ++i)
        {
            if (rpm <= curve[i].rpm)
            {
                const double t = (rpm - curve[i - 1].rpm) / (curve[i].rpm - curve[i - 1].rpm);
                return curve[i - 1].torque + t * (curve[i].torque - curve[i - 1].torque);
            }
        }
        return curve.back().torque;
    }

    VehicleParams mazdaMx5Na1993()
    {
        // Sources: kerb weight 955–962 kg, wheelbase 2265–2266 mm, front track 1410 mm, rear track 1428 mm,
        // 85 kW and 130–134 N·m, 185/60 R14 tyres, 4.300 final drive, turning circle 9.14 m (manufacturer and
        // independent figures collected from published sources; 0–60 mph, braking and lateral g from
        // Car and Driver and Motor Trend tests as reported on Wikipedia and in the Forza wiki).
        VehicleParams p;
        p.mass = 1035.0;              // kerb 960 kg plus a 75 kg driver (driver: estimate)
        p.inertiaRoll = 350.0;        // estimate
        p.inertiaPitch = 1100.0;      // estimate
        p.inertiaYaw = 1400.0;        // estimate
        p.distanceToFrontAxle = 1.10; // estimate: about 51% of the weight on the front axle
        p.distanceToRearAxle = 1.165; // from the 2265 mm wheelbase
        p.halfTrack = 0.7095;         // from the mean of 1410 and 1428 mm
        p.attachmentHeight = -0.15;   // estimate
        p.gripCoefficient = 1.0;      // estimate: typical dry-road peak for 185/60 R14 tyres
        p.maxBrakeForce = 9500.0;     // estimate: front discs and rear discs, no ABS in 1993
        p.frontBrakeShare = 0.65;     // estimate
        p.rollingResistance = 0.013;  // estimate
        p.dragArea = 0.7;             // estimate: Cd about 0.39 and about 1.8 m² frontal area
        p.airDensity = 1.2;
        p.maxSteerAngle = 0.52; // from the 9.14 m turning circle
        p.gravity = 9.81;
        p.timeStep = 0.001;

        p.front.springStiffness = 20000.0;  // estimate: body frequency about 1.4 Hz
        p.front.damperCoefficient = 1500.0; // estimate
        p.front.freeLength = 0.36;          // estimate
        p.front.unsprungMass = 35.0;        // estimate per wheel
        p.front.tyreStiffness = 200000.0;   // estimate for a 185/60 R14 tyre
        p.front.tyreDamping = 0.0;
        p.front.cornerStiffness = 55000.0; // estimate
        p.front.slipStiffness = 25000.0;   // estimate
        p.front.wheelRadius = 0.285;       // from 185/60 R14, loaded
        p.front.wheelInertia = 1.2;        // estimate

        p.rear = p.front;

        p.powertrain.enabled = true; // 1.6 B6-ZE with the M526 gearbox: ratios approximate (see README)
        return p;
    }

    void validate(const VehicleParams &p)
    {
        requirePositive(p.mass, "mass");
        requirePositive(p.inertiaRoll, "inertiaRoll");
        requirePositive(p.inertiaPitch, "inertiaPitch");
        requirePositive(p.inertiaYaw, "inertiaYaw");
        requirePositive(p.distanceToFrontAxle, "distanceToFrontAxle");
        requirePositive(p.distanceToRearAxle, "distanceToRearAxle");
        requirePositive(p.halfTrack, "halfTrack");
        if (!std::isfinite(p.attachmentHeight))
        {
            throw std::invalid_argument("attachmentHeight must be finite");
        }
        requireNonNegative(p.gripCoefficient, "gripCoefficient");
        requireNonNegative(p.maxDriveForce, "maxDriveForce");
        requirePositive(p.topSpeed, "topSpeed");
        requireNonNegative(p.maxBrakeForce, "maxBrakeForce");
        requireFraction(p.frontBrakeShare, "frontBrakeShare");
        requireNonNegative(p.rollingResistance, "rollingResistance");
        requireNonNegative(p.dragArea, "dragArea");
        requirePositive(p.airDensity, "airDensity");
        requirePositive(p.maxSteerAngle, "maxSteerAngle");
        requirePositive(p.gravity, "gravity");
        requirePositive(p.timeStep, "timeStep");
        validateAxle(p.front, p.timeStep, "front");
        validateAxle(p.rear, p.timeStep, "rear");

        const Powertrain &pt = p.powertrain;
        for (double ratio : pt.gearRatios)
        {
            requirePositive(ratio, "powertrain gear ratio");
        }
        requirePositive(pt.finalDrive, "finalDrive");
        requireFraction(pt.driveEfficiency, "driveEfficiency");
        requirePositive(pt.idleRpm, "idleRpm");
        requirePositive(pt.redlineRpm, "redlineRpm");
        requireNonNegative(pt.shiftInterruption, "shiftInterruption");
        if (pt.downshiftRpm >= pt.upshiftRpm)
        {
            throw std::invalid_argument("downshiftRpm must be below upshiftRpm");
        }
    }

} // namespace vehicle
