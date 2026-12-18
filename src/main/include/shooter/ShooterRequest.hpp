#ifndef SHOOTER_REQUEST_H
#define SHOOTER_REQUEST_H
#pragma once

#include "shooter/ShooterFlywheel.hpp"

#include <units/math.h>
#include <units/acceleration.h>
#include <units/velocity.h>

enum class FlywheelRequestType { kOpenLoop = 0, kClosedLoop = 1 };

class ShooterRequest {
public:
    using ControlParameters = ShooterFlywheel::ControlParameters;
    using Flywheel = ShooterFlywheel::Flywheel;

    virtual ~ShooterRequest() = default;

    /**
     * \brief Applies this swerve request to the given modules.
     * This is typically called by the SwerveDrivetrain.
     *
     * \param parameters Parameters the control request needs to calculate the module state
     * \param flywheel Motors to which the control request is applied
     * \returns Status code of sending the request
     */
    virtual units::meters_per_second_t Apply(ControlParameters const& parameters, Flywheel& flywheel) = 0;
};

/**
 * \brief Does nothing to the flywheel. This is the default state of a newly
 * created shooter flywheel.
 */
class Idle : public ShooterRequest {
public:
    units::meters_per_second_t Apply(ShooterRequest::ControlParameters const&, ShooterRequest::Flywheel&) override { return -1_mps; }
};

class ShooterBrake : public ShooterRequest {
public:
    units::meters_per_second_t Apply(ControlParameters const& parameters, Flywheel& flywheel) override {
        flywheel.motor.StopMotor();
        flywheel.feeder.StopMotor();
        return 0_mps;
    }
};

using meters_per_turn = units::compound_unit<units::meter, units::inverse<units::turns>>;
using meters_per_turn_t = units::unit_t<meters_per_turn>;

static constexpr meters_per_turn_t ConvertMetersToTurns(ShooterFlywheel::ControlParameters input) {
    return (input.kWheelRadius * 2 * std::numbers::pi) / (input.kGearRatio * 1_tr);
};


template <typename T, typename T1, typename T2>
static T Clamp(T value, T1 min, T2 max) {
    static_assert(units::traits::is_unit_t<T>::value, "Unit types are not compatible.");
    static_assert(units::traits::is_convertible_unit_t<T, T1>::value, "Unit types are not compatible.");
    static_assert(units::traits::is_convertible_unit_t<T, T2>::value, "Unit types are not compatible.");
    return units::math::min(max, units::math::max(min, value));
}

class RotationRequest : public ShooterRequest {
public:
    /**
     * \brief The speeds to apply to the flywheel.
     */
    units::turns_per_second_t Speeds{};
    /**
     * \brief The type of output to apply to the flywheel.
     */
    FlywheelRequestType Type = FlywheelRequestType::kClosedLoop;
    /**
     * \brief The speeds factor to apply to the feeder.
     */
    units::dimensionless::scalar_t FeederFactor{};

    units::meters_per_second_t Apply(ControlParameters const& parameters, Flywheel& flywheel) override {
        units::meters_per_second_t desired =
            ConvertMetersToTurns(parameters) * Clamp(Speeds, 0_tps, (parameters.kMaxSurfaceSpeed / ConvertMetersToTurns(parameters)));
        if (Type == FlywheelRequestType::kOpenLoop) {
            flywheel.motor.SetVoltage((Speeds / (parameters.kMaxSurfaceSpeed / ConvertMetersToTurns(parameters))) * 12_V);
        } else {
            flywheel.controller.SetSetpoint(desired(), rev::spark::SparkLowLevel::ControlType::kVelocity);
        }

        if (FeederFactor != units::dimensionless::scalar_t{0.0}) {
            flywheel.feederControl.SetSetpoint((desired * FeederFactor)(), rev::spark::SparkLowLevel::ControlType::kVelocity);
        } else {
            flywheel.feeder.StopMotor();
        }
        return desired;
    }

    /**
     * \brief Modifies the Speeds parameter and returns itself.
     *
     * The velocity in the flywheel in turns per second, so this determines how fast to travel forward.
     * Must be equal or greater than 0.
     *
     * \param newVelocity Parameter to modify
     * \returns this object
     */
    RotationRequest& WithSpeeds(units::turns_per_second_t newVelocity) & {
        this->Speeds = std::move(newVelocity);
        if (Speeds < 0_tps) {
            this->Speeds = 0_tps;
        }
        return *this;
    }
    /**
     * \brief Modifies the Speeds parameter and returns itself.
     *
     * The velocity in the flywheel in turns per second, so this determines how fast to travel forward.
     * Must be equal or greater than 0.
     *
     * \param newVelocity Parameter to modify
     * \returns this object
     */
    RotationRequest&& WithSpeeds(units::turns_per_second_t newVelocity) && {
        this->Speeds = std::move(newVelocity);
        if (Speeds < 0_tps) {
            this->Speeds = 0_tps;
        }
        return std::move(*this);
    }

    /**
     * \brief Modifies the Type parameter and returns itself.
     *
     * The flywheel operates with closed loop where feedback and feedforward is used.
     * The flywheel operates with open loop where estimated speeds are used from voltages.
     *
     * \param newType Parameter to modify
     * \returns this object
     */
    RotationRequest& WithType(FlywheelRequestType newType) & {
        this->Type = std::move(newType);
        return *this;
    }
    /**
     * \brief Modifies the Type parameter and returns itself.
     *
     * The flywheel operates with closed loop where feedback and feedforward is used.
     * The flywheel operates with open loop where estimated speeds are used from voltages.
     *
     * \param newType Parameter to modify
     * \returns this object
     */
    RotationRequest&& WithType(FlywheelRequestType newType) && {
        this->Type = std::move(newType);
        return std::move(*this);
    }

    /**
     * \brief Modifies the FeederFactor parameter and returns itself.
     *
     * The feeder operates with closed loop where feedback is used.
     *
     * \param newFactor Parameter to modify
     * \returns this object
     */
    RotationRequest& WithFeederFactor(units::dimensionless::scalar_t newFactor) & {
        this->FeederFactor = std::move(newFactor);
        return *this;
    }
    /**
     * \brief Modifies the FeederFactor parameter and returns itself.
     *
     * The feeder operates with closed loop where feedback is used.
     *
     * \param newFactor Parameter to modify
     * \returns this object
     */
    RotationRequest&& WithFeederFactor(units::dimensionless::scalar_t newFactor) && {
        this->FeederFactor = std::move(newFactor);
        return std::move(*this);
    }
};

class SurfaceRequest : public ShooterRequest {
public:
    /**
     * \brief The speeds to apply to the flywheel.
     */
    units::meters_per_second_t Speeds{};
    /**
     * \brief The type of output to apply to the flywheel.
     */
    FlywheelRequestType Type = FlywheelRequestType::kClosedLoop;
    /**
     * \brief The speeds to apply to the feeder.
     */
    units::dimensionless::scalar_t FeederFactor{};


    units::meters_per_second_t Apply(ControlParameters const& parameters, Flywheel& flywheel) override {
        units::meters_per_second_t desired = Clamp(Speeds, 0_mps, parameters.kMaxSurfaceSpeed);
        if (Type == FlywheelRequestType::kOpenLoop) {
            flywheel.motor.SetVoltage((Speeds / parameters.kMaxSurfaceSpeed) * 12_V);
        } else {
            flywheel.controller.SetSetpoint(desired(), rev::spark::SparkLowLevel::ControlType::kVelocity);
        }

        if (FeederFactor != units::dimensionless::scalar_t{0.0}) {
            flywheel.feederControl.SetSetpoint((desired * FeederFactor)(), rev::spark::SparkLowLevel::ControlType::kVelocity);
        } else {
            flywheel.feeder.StopMotor();
        }
        return desired;
    }
    /**
     * \brief Modifies the Speeds parameter and returns itself.
     *
     * The velocity in the flywheel in meters per second, so this determines how fast to travel forward.
     * Must be equal or greater than 0.
     *
     * \param newVelocity Parameter to modify
     * \returns this object
     */
    SurfaceRequest& WithSpeeds(units::meters_per_second_t newVelocity) & {
        this->Speeds = std::move(newVelocity);
        if (Speeds < 0_mps) {
            this->Speeds = 0_mps;
        }
        return *this;
    }
    /**
     * \brief Modifies the Speeds parameter and returns itself.
     *
     * The velocity in the flywheel in meters per second, so this determines how fast to travel forward.
     * Must be equal or greater than 0.
     *
     * \param newVelocity Parameter to modify
     * \returns this object
     */
    SurfaceRequest&& WithSpeeds(units::meters_per_second_t newVelocity) && {
        this->Speeds = std::move(newVelocity);
        if (Speeds < 0_mps) {
            this->Speeds = 0_mps;
        }
        return std::move(*this);
    }
    /**
     * \brief Modifies the Type parameter and returns itself.
     *
     * The flywheel operates with closed loop where feedback and feedforward is used.
     * The flywheel operates with open loop where estimated speeds are used from voltages.
     *
     * \param newType Parameter to modify
     * \returns this object
     */
    SurfaceRequest& WithType(FlywheelRequestType newType) & {
        this->Type = std::move(newType);
        return *this;
    }
    /**
     * \brief Modifies the Type parameter and returns itself.
     *
     * The flywheel operates with closed loop where feedback and feedforward is used.
     * The flywheel operates with open loop where estimated speeds are used from voltages.
     *
     * \param newType Parameter to modify
     * \returns this object
     */
    SurfaceRequest&& WithType(FlywheelRequestType newType) && {
        this->Type = std::move(newType);
        return std::move(*this);
    }

    /**
     * \brief Modifies the FeederFactor parameter and returns itself.
     *
     * The feeder operates with closed loop where feedback is used.
     *
     * \param newFactor Parameter to modify
     * \returns this object
     */
    SurfaceRequest& WithFeederFactor(units::dimensionless::scalar_t newFactor) & {
        this->FeederFactor = std::move(newFactor);
        return *this;
    }
    /**
     * \brief Modifies the FeederFactor parameter and returns itself.
     *
     * The feeder operates with closed loop where feedback is used.
     *
     * \param newFactor Parameter to modify
     * \returns this object
     */
    SurfaceRequest&& WithFeederFactor(units::dimensionless::scalar_t newFactor) && {
        this->FeederFactor = std::move(newFactor);
        return std::move(*this);
    }
};
/**
 * \brief Calculates the flywheel surface velocity required to hit a target at a
 * specified horizontal distance.
 *
 * This request is intended for autonomous shot calculation where the target
 * distance are known.
 */
class IdealDistanceRequest : public ShooterRequest {
public:
    /** Desired horizontal distance to the target */
    units::meter_t targetDistance;

    FlywheelRequestType Type = FlywheelRequestType::kClosedLoop;

    /**
     * \brief The speeds to apply to the feeder.
     */
    units::dimensionless::scalar_t FeederFactor{};

    // Data For Shooter
    // 46 in | 22 mps
    // 56 in | 22.5 mps
    // 68 in | 24 mps
    // 72 in | 25 mps
    // 80 in | 25.5 mps
    // 89 in | 26 mps
    // 95 in | 26.25 mps
    // 101 in | 26.5 mps
    // 114 in | 27.5 mps

    // https://www.desmos.com/calculator
    // Add this table, x1 | y1
    // Perform y1~ax1^2+bx1^1+c
    // R^2 must be > 0.95, ideally near ~0.97+

    static constexpr double a = -0.000602245;
    static constexpr double b = 0.178677;
    static constexpr double c = 14.83597;
    // R^2 = 0.9742

    units::meters_per_second_t Apply(ControlParameters const& parameters, Flywheel& flywheel) override {
        if (targetDistance <= 20_in || targetDistance >= 150_in) {
            return ShooterBrake{}.Apply(parameters, flywheel);  // impossible shot geometry
        }

        double x = targetDistance.convert<units::inch>().value();
        units::meters_per_second_t estimatedSpeed{a * x * x + b * x + c};

        return SurfaceRequest{}.WithSpeeds(estimatedSpeed).WithType(Type).WithFeederFactor(FeederFactor).Apply(parameters, flywheel);
    }

    IdealDistanceRequest& WithDistance(units::meter_t distance) & {
        this->targetDistance = std::move(distance);
        return *this;
    }

    IdealDistanceRequest&& WithDistance(units::meter_t distance) && {
        this->targetDistance = std::move(distance);
        return std::move(*this);
    }

    IdealDistanceRequest& WithType(FlywheelRequestType newType) & {
        this->Type = std::move(newType);
        return *this;
    }

    IdealDistanceRequest&& WithType(FlywheelRequestType newType) && {
        this->Type = std::move(newType);
        return std::move(*this);
    }

    IdealDistanceRequest& WithFeederFactor(units::dimensionless::scalar_t newFactor) & {
        this->FeederFactor = std::move(newFactor);
        return *this;
    }

    IdealDistanceRequest&& WithFeederFactor(units::dimensionless::scalar_t newFactor) && {
        this->FeederFactor = std::move(newFactor);
        return std::move(*this);
    }
};

class IdealTargetRequest : public ShooterRequest {
public:
    frc::Translation3d target;

    units::meter_t maxError = 18.85_in;

    FlywheelRequestType Type = FlywheelRequestType::kClosedLoop;

    /**
     * \brief The speeds to apply to the feeder.
     */
    units::dimensionless::scalar_t FeederFactor{};


    units::meters_per_second_t Apply(ControlParameters const& parameters, Flywheel& flywheel) override {
        // 1. Get 2D translations for the XY plane
        frc::Translation2d robotTrans = parameters.shooterPose.Translation().ToTranslation2d();
        frc::Translation2d targetTrans = target.ToTranslation2d();

        // 2. Calculate the distance between them
        // .Distance() returns the scalar magnitude between two translations
        units::meter_t horizontalDistance = robotTrans.Distance(targetTrans);

        // 3. Calculate spatial error (perpendicular miss distance)
        // Create a vector from robot to target
        frc::Translation2d toTarget = targetTrans - robotTrans;

        // Get the rotation of the vector pointing at the target
        frc::Rotation2d targetAngle = toTarget.Angle();

        // Get the shooter's current horizontal heading (Yaw)
        frc::Rotation2d shooterHeading = parameters.shooterPose.Rotation().ToRotation2d();

        // The angular error is the difference
        frc::Rotation2d angularError = targetAngle - shooterHeading;

        // Spatial error = distance * sin(theta)
        // This is the cross-track error at the target's distance
        units::meter_t spatialError = units::math::abs(horizontalDistance * angularError.Sin());

        // BOUNDS CHECK:
        // If we're pointed the wrong way (miss > maxError) or we are flipped to the opposite side
        if (spatialError > maxError || units::math::abs(angularError.Degrees()) > 90_deg) {
            return IdealDistanceRequest{}.WithDistance(horizontalDistance).WithType(Type).WithFeederFactor(0.0).Apply(parameters, flywheel);
        }

        // 4. Delegate to IdealDistanceRequest for the physics calculation
        // This uses shooterPose.Z() and shooterPose.Rotation().Y() (Pitch) internally
        return IdealDistanceRequest{}.WithDistance(horizontalDistance).WithType(Type).WithFeederFactor(FeederFactor).Apply(parameters, flywheel);
    }

    IdealTargetRequest& WithTarget(frc::Translation3d newTarget) & {
        this->target = std::move(newTarget);
        return *this;
    }

    IdealTargetRequest&& WithTarget(frc::Translation3d newTarget) && {
        this->target = std::move(newTarget);
        return std::move(*this);
    }

    IdealTargetRequest& WithMaxError(units::meter_t error) & {
        this->maxError = std::move(error);
        return *this;
    }

    IdealTargetRequest&& WithMaxError(units::meter_t error) && {
        this->maxError = std::move(error);
        return std::move(*this);
    }

    IdealTargetRequest& WithType(FlywheelRequestType newType) & {
        this->Type = std::move(newType);
        return *this;
    }

    IdealTargetRequest&& WithType(FlywheelRequestType newType) && {
        this->Type = std::move(newType);
        return std::move(*this);
    }

    IdealTargetRequest& WithFeederFactor(units::dimensionless::scalar_t newFactor) & {
        this->FeederFactor = std::move(newFactor);
        return *this;
    }

    IdealTargetRequest&& WithFeederFactor(units::dimensionless::scalar_t newFactor) && {
        this->FeederFactor = std::move(newFactor);
        return std::move(*this);
    }
};

#endif