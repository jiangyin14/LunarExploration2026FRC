package frc.robot.subsystems.fuel;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.wpilibj.DriverStation;
import frc.robot.constants.CanIdConstants;
import frc.robot.constants.FuelMechanismConstants;

/** Falcon 500/TalonFX implementation for the Fuel intake roller on CAN ID 10. */
public final class TalonFxIntakeIO implements IntakeIO {
  private static final CANBus MECHANISM_CAN_BUS =
      new CANBus(CanIdConstants.MECHANISM_CAN_BUS);

  private final TalonFX motor = new TalonFX(CanIdConstants.INTAKE, MECHANISM_CAN_BUS);
  private final DutyCycleOut dutyCycleRequest =
      new DutyCycleOut(0.0).withEnableFOC(FuelMechanismConstants.INTAKE_ENABLE_FOC);
  private final StatusSignal<Boolean> proLicensedSignal = motor.getIsProLicensed(false);
  private final StatusSignal<Boolean> unlicensedFeatureFaultSignal =
      motor.getFault_UnlicensedFeatureInUse(false);
  private final SlewRateLimiter outputLimiter =
      new SlewRateLimiter(
          FuelMechanismConstants.INTAKE_FORWARD_DUTY_CYCLE
              / FuelMechanismConstants.INTAKE_RAMP_TIME_SECONDS);
  private double targetDutyCycle;
  private double appliedDutyCycle;

  public TalonFxIntakeIO() {
    TalonFXConfiguration config = new TalonFXConfiguration();
    config.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    config.CurrentLimits.SupplyCurrentLimit =
        FuelMechanismConstants.INTAKE_SUPPLY_CURRENT_LIMIT_AMPS;
    config.CurrentLimits.SupplyCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLowerLimit =
        FuelMechanismConstants.INTAKE_SUPPLY_CURRENT_LOWER_LIMIT_AMPS;
    config.CurrentLimits.SupplyCurrentLowerTime =
        FuelMechanismConstants.INTAKE_SUPPLY_CURRENT_LOWER_TIME_SECONDS;
    config.CurrentLimits.StatorCurrentLimit =
        FuelMechanismConstants.INTAKE_STATOR_CURRENT_LIMIT_AMPS;
    config.CurrentLimits.StatorCurrentLimitEnable = true;

    applyConfiguration(config);
    motor.optimizeBusUtilization();
    BaseStatusSignal.setUpdateFrequencyForAll(
        1.0, proLicensedSignal, unlicensedFeatureFaultSignal);
    stop();
  }

  @Override
  public void updateOutputs() {
    appliedDutyCycle = outputLimiter.calculate(targetDutyCycle);
    motor.setControl(dutyCycleRequest.withOutput(appliedDutyCycle));
  }

  @Override
  public void runForward() {
    setTargetOutput(FuelMechanismConstants.INTAKE_FORWARD_DUTY_CYCLE);
  }

  @Override
  public void runReverse() {
    setTargetOutput(FuelMechanismConstants.INTAKE_REVERSE_DUTY_CYCLE);
  }

  @Override
  public void stop() {
    targetDutyCycle = 0.0;
    appliedDutyCycle = 0.0;
    outputLimiter.reset(0.0);
    motor.setControl(dutyCycleRequest.withOutput(0.0));
  }

  @Override
  public boolean isHardwareBound() {
    return true;
  }

  @Override
  public boolean isConnected() {
    return motor.isConnected(0.25);
  }

  @Override
  public double getAppliedDutyCycle() {
    return appliedDutyCycle;
  }

  @Override
  public double getTargetDutyCycle() {
    return targetDutyCycle;
  }

  @Override
  public String getMotorModel() {
    return "Falcon 500";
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
    return FuelMechanismConstants.INTAKE_ENABLE_FOC;
  }

  @Override
  public boolean hasUnlicensedFeatureFault() {
    return Boolean.TRUE.equals(unlicensedFeatureFaultSignal.getValue());
  }

  private void setTargetOutput(double requestedDutyCycle) {
    targetDutyCycle = requestedDutyCycle * FuelMechanismConstants.INTAKE_OUTPUT_SIGN;
  }

  private void applyConfiguration(TalonFXConfiguration configuration) {
    StatusCode status = motor.getConfigurator().apply(configuration);
    if (!status.isOK()) {
      DriverStation.reportWarning("Intake configuration failed: " + status, false);
    }
  }
}
