package frc.robot.subsystems.fuel;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.wpilibj.DriverStation;
import frc.robot.constants.CanIdConstants;
import frc.robot.constants.FuelMechanismConstants;

/** CTRE implementation for the three Kraken X60 shooter motors. */
public final class TalonFxShooterIO implements ShooterIO {
  private static final CANBus MECHANISM_CAN_BUS =
      new CANBus(CanIdConstants.MECHANISM_CAN_BUS);

  private final TalonFX s1Leader =
      new TalonFX(CanIdConstants.SHOOTER_S1, MECHANISM_CAN_BUS);
  private final TalonFX s2Follower =
      new TalonFX(CanIdConstants.SHOOTER_S2, MECHANISM_CAN_BUS);
  private final TalonFX s3Follower =
      new TalonFX(CanIdConstants.SHOOTER_S3, MECHANISM_CAN_BUS);
  private final DutyCycleOut dutyCycleRequest = new DutyCycleOut(0.0).withEnableFOC(false);
  private final SlewRateLimiter outputLimiter =
      new SlewRateLimiter(
          FuelMechanismConstants.SHOOTER_DUTY_CYCLE
              / FuelMechanismConstants.SHOOTER_RAMP_TIME_SECONDS);
  private double targetDutyCycle;
  private double appliedDutyCycle;

  public TalonFxShooterIO() {
    TalonFXConfiguration config = new TalonFXConfiguration();
    config.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    config.CurrentLimits.SupplyCurrentLimit =
        FuelMechanismConstants.SHOOTER_SUPPLY_CURRENT_LIMIT_AMPS;
    config.CurrentLimits.SupplyCurrentLimitEnable = true;
    config.CurrentLimits.StatorCurrentLimit =
        FuelMechanismConstants.SHOOTER_STATOR_CURRENT_LIMIT_AMPS;
    config.CurrentLimits.StatorCurrentLimitEnable = true;

    applyConfiguration("S1", s1Leader, config);
    applyConfiguration("S2", s2Follower, config);
    applyConfiguration("S3", s3Follower, config);

    s2Follower.setControl(
        new Follower(CanIdConstants.SHOOTER_S1, MotorAlignmentValue.Aligned));
    s3Follower.setControl(
        new Follower(CanIdConstants.SHOOTER_S1, MotorAlignmentValue.Opposed));

    s1Leader.optimizeBusUtilization();
    s2Follower.optimizeBusUtilization();
    s3Follower.optimizeBusUtilization();
    stop();
  }

  @Override
  public void updateOutputs() {
    appliedDutyCycle = outputLimiter.calculate(targetDutyCycle);
    s1Leader.setControl(dutyCycleRequest.withOutput(appliedDutyCycle));
  }

  @Override
  public void runForward() {
    targetDutyCycle = FuelMechanismConstants.SHOOTER_FORWARD_DUTY_CYCLE;
  }

  @Override
  public void runReverse() {
    targetDutyCycle = FuelMechanismConstants.SHOOTER_REVERSE_DUTY_CYCLE;
  }

  @Override
  public void stop() {
    targetDutyCycle = 0.0;
    appliedDutyCycle = 0.0;
    outputLimiter.reset(0.0);
    s1Leader.setControl(dutyCycleRequest.withOutput(0.0));
  }

  @Override
  public boolean isHardwareBound() {
    return true;
  }

  @Override
  public double getTargetDutyCycle() {
    return targetDutyCycle;
  }

  @Override
  public double getAppliedDutyCycle() {
    return appliedDutyCycle;
  }

  @Override
  public String getMotorModel() {
    return "Kraken X60";
  }

  private static void applyConfiguration(
      String motorName, TalonFX motor, TalonFXConfiguration configuration) {
    StatusCode status = motor.getConfigurator().apply(configuration);
    if (!status.isOK()) {
      DriverStation.reportWarning(
          "Shooter " + motorName + " configuration failed: " + status, false);
    }
  }
}
