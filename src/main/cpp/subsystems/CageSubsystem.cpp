#include "subsystems/CageSubsystem.hpp"

#include "Constants.hpp"
#include <frc/smartdashboard/SmartDashboard.h>

#include <atomic>

// Sneaky hack because I can not be bothered to put more logic into this class
std::atomic<bool> subsystemCageIsCompressed{true};

CageSubsystem::CageSubsystem() : m_solenoid{frc::PneumaticsModuleType::REVPH, Cage::SolenoidId::kForwardChannelId, Cage::SolenoidId::kReverseChannelId} {
    CompressCage();

    SetName("Cage Subsystem");
    frc::SmartDashboard::PutData(this);
}

void CageSubsystem::Periodic() {
    frc::SmartDashboard::PutString("Cage State", IsCageExpanded() ? "Expanded" : IsCageCompressed() ? "Compressed" : "Unmoved");
}

void CageSubsystem::ExpandCage() {
    m_solenoid.Set(frc::DoubleSolenoid::Value::kForward);
    subsystemCageIsCompressed.store(false, std::memory_order_relaxed);
}

void CageSubsystem::CompressCage() {
    m_solenoid.Set(frc::DoubleSolenoid::Value::kReverse);
    subsystemCageIsCompressed.store(true, std::memory_order_relaxed);
}

bool CageSubsystem::IsCageExpanded() {
    return m_solenoid.Get() == frc::DoubleSolenoid::Value::kForward;
}

bool CageSubsystem::IsCageCompressed() {
    return m_solenoid.Get() == frc::DoubleSolenoid::Value::kReverse;
}