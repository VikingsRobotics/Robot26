// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "RobotContainer.hpp"

#include "Constants.hpp"

#include <frc/RobotState.h>
#include <frc/smartdashboard/SmartDashboard.h>
#include <pathplanner/lib/auto/CommandUtil.h>
#include <pathplanner/lib/auto/NamedCommands.h>

#include "commands/CageControllerCommand.hpp"
#include "commands/ElevatorControllerCommand.hpp"

#include <frc2/command/RunCommand.h>

#include <frc2/command/Commands.h>
#include <frc/DriverStation.h>

#include <frc/DataLogManager.h>

#include "shooter/ShooterRequest.hpp"

RobotContainer::RobotContainer() : joystick{Swerve::TeleopOperator::kDriverControllerPort}, controller{Shooter::TeleopOperator::kShooterControllerPort} {
    swerveSubsystem.SetDefaultCommand(SwerveJoystickMoveCommand{&swerveSubsystem, joystick}.WithAxisLimited(false).WithFieldCentric(true).WithDeadband(
        Swerve::TeleopOperator::kDriveDeadband, Swerve::TeleopOperator::kDriveDeadband, Swerve::TeleopOperator::kDriveAngleDeadband));
    shooterSubsystem.SetDefaultCommand(ShooterControllerCommand{&shooterSubsystem, controller});
    cageSubsystem.SetDefaultCommand(CageControllerCommand{&cageSubsystem, controller});
    elevatorSubsystem.SetDefaultCommand(ElevatorControllerCommand{&elevatorSubsystem, controller});


    ConfigureBindings();
}

void RobotContainer::ConfigureBindings() {
    pathplanner::NamedCommands::registerCommand("Elevator Up", frc2::cmd::Run(
                                                                   [&]() {
                                                                       if (!elevatorSubsystem.IsElevatorUp()) elevatorSubsystem.PutElevatorUp();
                                                                   },
                                                                   {&elevatorSubsystem})
                                                                   .WithTimeout(0.3_s));
    pathplanner::NamedCommands::registerCommand("Elevator Down", frc2::cmd::Run(
                                                                     [&]() {
                                                                         if (!elevatorSubsystem.IsElevatorDown()) elevatorSubsystem.PutElevatorDown();
                                                                     },
                                                                     {&elevatorSubsystem})
                                                                     .WithTimeout(0.3_s));

    pathplanner::NamedCommands::registerCommand("Cage Compress", frc2::cmd::Run(
                                                                     [&]() {
                                                                         if (!cageSubsystem.IsCageCompressed()) cageSubsystem.CompressCage();
                                                                     },
                                                                     {&elevatorSubsystem})
                                                                     .WithTimeout(0.3_s));
    pathplanner::NamedCommands::registerCommand("Cage Expand", frc2::cmd::Run(
                                                                   [&]() {
                                                                       if (!cageSubsystem.IsCageExpanded()) cageSubsystem.ExpandCage();
                                                                   },
                                                                   {&elevatorSubsystem})
                                                                   .WithTimeout(0.3_s));


    // SHOOT COMMANDS ALSO COMPRESS THE CAGE AFTER A TIME
    // YOU NEED TO EXPAND THE CAGE LATER IF YOU EXPECT MORE FUEL

    pathplanner::NamedCommands::registerCommand(
        "Shoot Target",
        frc2::cmd::Run(
            [&]() {
                shooterSubsystem.SetControl(
                    IdealTargetRequest{}
                        .WithTarget(frc::DriverStation::GetAlliance().value_or(frc::DriverStation::Alliance::kBlue) == frc::DriverStation::Alliance::kBlue ?
                                        Shooter::kBlueShootLocation :
                                        Shooter::kRedShootLocation)
                        .WithFeederFactor(0));
            },
            {&elevatorSubsystem})
            .WithTimeout(Shooter::TeleopOperator::kTimeout)
            .AndThen(frc2::cmd::Run(
                [&]() {
                    shooterSubsystem.SetControl(
                        IdealTargetRequest{}
                            .WithTarget(frc::DriverStation::GetAlliance().value_or(frc::DriverStation::Alliance::kBlue) == frc::DriverStation::Alliance::kBlue ?
                                            Shooter::kBlueShootLocation :
                                            Shooter::kRedShootLocation)
                            .WithFeederFactor(Shooter::TeleopOperator::kFeederFactor));
                },
                {&elevatorSubsystem}))
            .WithTimeout(Shooter::TeleopOperator::kAutoTime)
            .AlongWith(frc2::cmd::Wait(Shooter::TeleopOperator::kCompressTime)
                           .AndThen(frc2::cmd::RunOnce([&]() { cageSubsystem.CompressCage(); }, {&cageSubsystem}))));

    autoChooser = pathplanner::AutoBuilder::buildAutoChooser();
    frc::SmartDashboard::PutData(&swerveSubsystem);
    frc::SmartDashboard::PutData(&shooterSubsystem);
    frc::SmartDashboard::PutData(&cageSubsystem);
    frc::SmartDashboard::PutData(&elevatorSubsystem);

    frc::SmartDashboard::PutData(&autoChooser);

    moveSwerve.WithAxisLimited(false).WithFieldCentric(true).WithDeadband(Swerve::TeleopOperator::kDriveDeadband, Swerve::TeleopOperator::kDriveDeadband,
                                                                          Swerve::TeleopOperator::kDriveAngleDeadband);
    frc::SmartDashboard::PutData(&moveSwerve);
    frc::SmartDashboard::PutData(&lookSwerve);

    frc::SmartDashboard::PutData(&importantCommand);

    frc::SmartDashboard::PutData(&controllerShooter);

    swerveSubsystem.AddFunctionCallbackOnTelemerty(
        [this](SwerveDrivetrain::SwerveDriveState const& state) { shooterSubsystem.UpdateShooterPosition(state.Pose); });
}

frc2::Command* RobotContainer::GetAutonomousCommand() {
    return autoChooser.GetSelected();
}
