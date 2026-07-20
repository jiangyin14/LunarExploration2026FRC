package frc.robot.subsystems.fuel;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.wpilibj.DriverStation;
import frc.robot.constants.CanIdConstants;
import frc.robot.constants.FuelMechanismConstants;

/** TalonFX implementation for the chain-driven Intake-F motor on CAN ID 24. */
public final class TalonFxIntakeDeployIO implements IntakeDeployIO {
  private static final CANBus MECHANISM_CAN_BUS =
      new CANBus(CanIdConstants.MECHANISM_CAN_BUS);

  private final TalonFX motor = new TalonFX(CanIdConstants.INTAKE_F, MECHANISM_CAN_BUS);
  private final DutyCycleOut dutyCycleRequest =
      new DutyCycleOut(0.0).withEnableFOC(FuelMechanismConstants.INTAKE_F_ENABLE_FOC);
  private final StatusSignal<Boolean> proLicensedSignal = motor.getIsProLicensed(false);
  private final StatusSignal<Boolean> unlicensedFeatureFaultSignal =
      motor.getFault_UnlicensedFeatureInUse(false);
  private double appliedDutyCycle;

  public TalonFxIntakeDeployIO() {
    TalonFXConfiguration config = new TalonFXConfiguration();
    config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    config.CurrentLimits.SupplyCurrentLimit =
        FuelMechanismConstants.INTAKE_F_SUPPLY_CURRENT_LIMIT_AMPS;
    config.CurrentLimits.SupplyCurrentLimitEnable = true;
    config.CurrentLimits.StatorCurrentLimit =
        FuelMechanismConstants.INTAKE_F_STATOR_CURRENT_LIMIT_AMPS;
    config.CurrentLimits.StatorCurrentLimitEnable = true;

    applyConfiguration(config);
    motor.optimizeBusUtilization();
    BaseStatusSignal.setUpdateFrequencyForAll(
        1.0, proLicensedSignal, unlicensedFeatureFaultSignal);
    stop();
  }

  @Override
  public void deploy() {
    setOutput(FuelMechanismConstants.INTAKE_F_DEPLOY_DUTY_CYCLE);
  }

  @Override
  public void retract() {
    setOutput(FuelMechanismConstants.INTAKE_F_RETRACT_DUTY_CYCLE);
  }

  @Override
  public void stop() {
    setOutput(0.0);
  }

  @Override
  public boolean isHardwareBound() {
    return true;
  }

  @Override
  public double getAppliedDutyCycle() {
    return appliedDutyCycle;
  }

  @Override
  public String getMotorModel() {
    return "Talon FX";
  }

  @Override
  public int getProDeviceCount() {
    return 1;
  }

  @Override
  public int getProLicensedDeviceCount() {
    return Boolean.TRUE.equals(proLicensedSignal.getValue()) ? 1 : 0;
  }

  @Override
  public boolean isFocRequested() {
    return FuelMechanismConstants.INTAKE_F_ENABLE_FOC;
  }

  @Override
  public boolean hasUnlicensedFeatureFault() {
    return Boolean.TRUE.equals(unlicensedFeatureFaultSignal.getValue());
  }

  private void setOutput(double requestedDutyCycle) {
    appliedDutyCycle = requestedDutyCycle * FuelMechanismConstants.INTAKE_F_OUTPUT_SIGN;
    motor.setControl(dutyCycleRequest.withOutput(appliedDutyCycle));
  }

  private void applyConfiguration(TalonFXConfiguration configuration) {
    StatusCode status = motor.getConfigurator().apply(configuration);
    if (!status.isOK()) {
      DriverStation.reportWarning("Intake-F configuration failed: " + status, false);
    }
  }
}
