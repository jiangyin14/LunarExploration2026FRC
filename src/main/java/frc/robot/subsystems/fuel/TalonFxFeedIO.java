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

/** Falcon 500/TalonFX implementation for the horizontal and vertical Fuel feeder motors. */
public final class TalonFxFeedIO implements FeedIO {
  private static final CANBus MECHANISM_CAN_BUS =
      new CANBus(CanIdConstants.MECHANISM_CAN_BUS);

  private final TalonFX horizontalMotor =
      new TalonFX(CanIdConstants.FEEDER_H, MECHANISM_CAN_BUS);
  private final TalonFX verticalMotor = new TalonFX(CanIdConstants.FEEDER_V, MECHANISM_CAN_BUS);
  private final DutyCycleOut horizontalRequest =
      new DutyCycleOut(0.0).withEnableFOC(FuelMechanismConstants.FEEDER_ENABLE_FOC);
  private final DutyCycleOut verticalRequest =
      new DutyCycleOut(0.0).withEnableFOC(FuelMechanismConstants.FEEDER_ENABLE_FOC);
  private final StatusSignal<Boolean> horizontalProLicensedSignal =
      horizontalMotor.getIsProLicensed(false);
  private final StatusSignal<Boolean> verticalProLicensedSignal =
      verticalMotor.getIsProLicensed(false);
  private final StatusSignal<Boolean> horizontalUnlicensedFeatureFaultSignal =
      horizontalMotor.getFault_UnlicensedFeatureInUse(false);
  private final StatusSignal<Boolean> verticalUnlicensedFeatureFaultSignal =
      verticalMotor.getFault_UnlicensedFeatureInUse(false);
  private double horizontalAppliedDutyCycle;
  private double verticalAppliedDutyCycle;

  public TalonFxFeedIO() {
    TalonFXConfiguration config = new TalonFXConfiguration();
    config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    config.CurrentLimits.SupplyCurrentLimit =
        FuelMechanismConstants.FEEDER_SUPPLY_CURRENT_LIMIT_AMPS;
    config.CurrentLimits.SupplyCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLowerLimit =
        FuelMechanismConstants.FEEDER_SUPPLY_CURRENT_LOWER_LIMIT_AMPS;
    config.CurrentLimits.SupplyCurrentLowerTime =
        FuelMechanismConstants.FEEDER_SUPPLY_CURRENT_LOWER_TIME_SECONDS;
    config.CurrentLimits.StatorCurrentLimit =
        FuelMechanismConstants.FEEDER_STATOR_CURRENT_LIMIT_AMPS;
    config.CurrentLimits.StatorCurrentLimitEnable = true;

    applyConfiguration("Feeder-H", horizontalMotor, config);
    applyConfiguration("Feeder-V", verticalMotor, config);
    horizontalMotor.optimizeBusUtilization();
    verticalMotor.optimizeBusUtilization();
    BaseStatusSignal.setUpdateFrequencyForAll(
        1.0,
        horizontalProLicensedSignal,
        verticalProLicensedSignal,
        horizontalUnlicensedFeatureFaultSignal,
        verticalUnlicensedFeatureFaultSignal);
    stop();
  }

  @Override
  public void runForward() {
    setOutputs(FuelMechanismConstants.FEEDER_FORWARD_DUTY_CYCLE);
  }

  @Override
  public void runForward(double verticalDutyCycle) {
    setHorizontalOutput(FuelMechanismConstants.FEEDER_FORWARD_DUTY_CYCLE);
    setVerticalOutput(verticalDutyCycle);
  }

  @Override
  public void runReverse() {
    setOutputs(FuelMechanismConstants.FEEDER_REVERSE_DUTY_CYCLE);
  }

  @Override
  public void runHorizontalOnly(double dutyCycle) {
    setHorizontalOutput(dutyCycle);
    setVerticalOutput(0.0);
  }

  @Override
  public void runVerticalOnly(double dutyCycle) {
    setHorizontalOutput(0.0);
    setVerticalOutput(dutyCycle);
  }

  @Override
  public void stop() {
    setOutputs(0.0);
  }

  @Override
  public boolean isHardwareBound() {
    return true;
  }

  @Override
  public double getHorizontalAppliedDutyCycle() {
    return horizontalAppliedDutyCycle;
  }

  @Override
  public double getVerticalAppliedDutyCycle() {
    return verticalAppliedDutyCycle;
  }

  @Override
  public String getMotorModel() {
    return "Falcon 500";
  }

  @Override
  public int getProDeviceCount() {
    return 2;
  }

  @Override
  public int getProLicensedDeviceCount() {
    int count = Boolean.TRUE.equals(horizontalProLicensedSignal.getValue()) ? 1 : 0;
    return count + (Boolean.TRUE.equals(verticalProLicensedSignal.getValue()) ? 1 : 0);
  }

  @Override
  public boolean isFocRequested() {
    return FuelMechanismConstants.FEEDER_ENABLE_FOC;
  }

  @Override
  public boolean hasUnlicensedFeatureFault() {
    return Boolean.TRUE.equals(horizontalUnlicensedFeatureFaultSignal.getValue())
        || Boolean.TRUE.equals(verticalUnlicensedFeatureFaultSignal.getValue());
  }

  private void setOutputs(double requestedDutyCycle) {
    setHorizontalOutput(requestedDutyCycle);
    setVerticalOutput(requestedDutyCycle);
  }

  private void setHorizontalOutput(double requestedDutyCycle) {
    horizontalAppliedDutyCycle =
        requestedDutyCycle * FuelMechanismConstants.FEEDER_H_OUTPUT_SIGN;
    horizontalMotor.setControl(horizontalRequest.withOutput(horizontalAppliedDutyCycle));
  }

  private void setVerticalOutput(double requestedDutyCycle) {
    verticalAppliedDutyCycle = requestedDutyCycle * FuelMechanismConstants.FEEDER_V_OUTPUT_SIGN;
    verticalMotor.setControl(verticalRequest.withOutput(verticalAppliedDutyCycle));
  }

  private static void applyConfiguration(
      String motorName, TalonFX motor, TalonFXConfiguration configuration) {
    StatusCode status = motor.getConfigurator().apply(configuration);
    if (!status.isOK()) {
      DriverStation.reportWarning(motorName + " configuration failed: " + status, false);
    }
  }
}
