package frc.robot.subsystems.intake;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Hardware;

public class IntakeSubsystem extends SubsystemBase {
  private final DutyCycleOut intakeMotorDutyCycle = new DutyCycleOut(0.0).withEnableFOC(true);

  private final TalonFX intakeMotor;

  // TODO: set rps
  private static final double TARGET_DUTYCYCLE = 0.5;

  public IntakeSubsystem() {
    // TODO: check with mech if motor on canivore or roborio
    intakeMotor = new TalonFX(Hardware.IntakeMotor);
    motorConfigs();
  }

  private void motorConfigs() {
    var talonFXConfigs = new TalonFXConfiguration();
    talonFXConfigs.MotorOutput.NeutralMode = NeutralModeValue.Coast; // KEEP THIS AT COAST
    talonFXConfigs.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;

    talonFXConfigs.CurrentLimits.StatorCurrentLimit = 80;
    talonFXConfigs.CurrentLimits.SupplyCurrentLimit = 40;
    talonFXConfigs.CurrentLimits.StatorCurrentLimitEnable = true;
    talonFXConfigs.CurrentLimits.SupplyCurrentLimitEnable = true;

    // TODO: set values
    talonFXConfigs.Slot0.kP = 0.0;
    talonFXConfigs.Slot0.kS = 0.0;
    talonFXConfigs.Slot0.kA = 0.0;

    // configurator
    StatusCode status = StatusCode.StatusCodeNotInitialized;
    for (int i = 0; i < 5; ++i) {
      status = intakeMotor.getConfigurator().apply(talonFXConfigs);
      if (status.isOK()) break;
    }
    if (!status.isOK()) {
      DriverStation.reportError("Failed to apply IntakeMotor configs: " + status, false);
    }
  }

  public Command startIntake() {
    return startEnd(
            () -> {
              runIntake(TARGET_DUTYCYCLE);
            },
            () -> {
              stopIntake();
            })
        .withName("Run Intake1");
  }

  private void runIntake(double dutycycle) {
    intakeMotor.setControl(intakeMotorDutyCycle.withOutput(dutycycle));
  }

  private void stopIntake() {
    intakeMotor.stopMotor();
  }
}
