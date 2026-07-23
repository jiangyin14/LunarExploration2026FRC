 package frc.robot.generated;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.KilogramSquareMeters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Volts;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import com.ctre.phoenix6.swerve.SwerveDrivetrain;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.ClosedLoopOutputType;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.DriveMotorArrangement;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.SteerFeedbackType;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.SteerMotorArrangement;
import com.ctre.phoenix6.swerve.SwerveModuleConstantsFactory;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.units.measure.MomentOfInertia;
import edu.wpi.first.units.measure.Voltage;
import frc.robot.constants.CanIdConstants;
import frc.robot.subsystems.drive.CommandSwerveDrivetrain;
import frc.robot.tuning.PidGains;
import frc.robot.tuning.TuningMotorTarget;
import java.util.EnumMap;
import java.util.Map;

/**
 * CTRE Tuner X compatible swerve constants.
 *
 * <p>Replace this file with the generated Tuner X file after CAN IDs, module locations, inversion,
 * drive ratio, and CANcoder offsets are measured on the real robot.
 */
public final class TunerConstants {
  private static final Current DRIVE_SUPPLY_CURRENT_LIMIT = Amps.of(70.0);
  private static final Current DRIVE_SUPPLY_CURRENT_LOWER_LIMIT = Amps.of(40.0);
  private static final double DRIVE_SUPPLY_CURRENT_LOWER_TIME_SECONDS = 1.0;
  private static final Current STEER_STATOR_CURRENT_LIMIT = Amps.of(60.0);

  public static final Slot0Configs LF_TURN_GAINS = steerGains(45.0, 0.1, 0.00, 0.10, 0.00, 0.0);
  public static final Slot0Configs LF_FB_GAINS = driveGains(0.10, 0.0, 0.0, 0.22, 0.124, 0.0);

  public static final Slot0Configs RF_TURN_GAINS = steerGains(45.0, 0.1, 0.00, 0.10, 0.00, 0.0);
  public static final Slot0Configs RF_FB_GAINS = driveGains(0.10, 0.0, 0.0, 0.22, 0.124, 0.0);

  public static final Slot0Configs LB_TURN_GAINS = steerGains(45.0, 0.1, 0.00, 0.10, 0.00, 0.0);
  public static final Slot0Configs LB_FB_GAINS = driveGains(0.10, 0.0, 0.0, 0.22, 0.124, 0.0);

  public static final Slot0Configs RB_TURN_GAINS = steerGains(45.0, 0.1, 0.00, 0.10, 0.00, 0.0);
  public static final Slot0Configs RB_FB_GAINS = driveGains(0.10, 0.0, 0.0, 0.22, 0.124, 0.0);

  private static final ClosedLoopOutputType STEER_CLOSED_LOOP_OUTPUT =
      ClosedLoopOutputType.Voltage;
  private static final ClosedLoopOutputType DRIVE_CLOSED_LOOP_OUTPUT =
      ClosedLoopOutputType.Voltage;

  private static final DriveMotorArrangement DRIVE_MOTOR_TYPE =
      DriveMotorArrangement.TalonFX_Integrated;
  private static final SteerMotorArrangement STEER_MOTOR_TYPE =
      SteerMotorArrangement.TalonFX_Integrated;

  // Phoenix Pro uses the fused rotor/CANcoder estimate; unlicensed devices fall back safely.
  private static final SteerFeedbackType STEER_FEEDBACK_TYPE = SteerFeedbackType.FusedCANcoder;

  private static final Current SLIP_CURRENT = Amps.of(120.0);

  private static final TalonFXConfiguration DRIVE_INITIAL_CONFIGS =
      new TalonFXConfiguration()
          .withCurrentLimits(
              new CurrentLimitsConfigs()
                  .withSupplyCurrentLimit(DRIVE_SUPPLY_CURRENT_LIMIT)
                  .withSupplyCurrentLowerLimit(DRIVE_SUPPLY_CURRENT_LOWER_LIMIT)
                  .withSupplyCurrentLowerTime(DRIVE_SUPPLY_CURRENT_LOWER_TIME_SECONDS)
                  .withSupplyCurrentLimitEnable(true));

  private static final TalonFXConfiguration STEER_INITIAL_CONFIGS =
      new TalonFXConfiguration()
          .withCurrentLimits(
              new CurrentLimitsConfigs()
                  .withStatorCurrentLimit(STEER_STATOR_CURRENT_LIMIT)
                  .withStatorCurrentLimitEnable(true));

  private static final CANcoderConfiguration ENCODER_INITIAL_CONFIGS =
      new CANcoderConfiguration();

  private static final Pigeon2Configuration PIGEON_CONFIGS = new Pigeon2Configuration();

  public static final CANBus kCANBus = new CANBus(CanIdConstants.SWERVE_CAN_BUS);

  public static final LinearVelocity kSpeedAt12Volts = MetersPerSecond.of(6.61);
  public static final double kMaxSpeedMetersPerSecond = kSpeedAt12Volts.in(MetersPerSecond);

  public static final AngularVelocity kMaxAngularRate = RotationsPerSecond.of(0.75);
  public static final double kMaxAngularRateRadiansPerSecond =
      kMaxAngularRate.in(RadiansPerSecond);

  public static final Distance kTrackWidth = Inches.of(18.6112598);
  public static final Distance kWheelBase = Inches.of(18.6062992);

  private static final double COUPLE_RATIO = 0.0;
  private static final double DRIVE_GEAR_RATIO = 4.666666666666667;
  private static final double STEER_GEAR_RATIO = 25.9;
  private static final Distance WHEEL_RADIUS = Inches.of(2.0);

  private static final boolean INVERT_LEFT_SIDE = false;
  private static final boolean INVERT_RIGHT_SIDE = true;

  private static final MomentOfInertia STEER_INERTIA = KilogramSquareMeters.of(0.01);
  private static final MomentOfInertia DRIVE_INERTIA = KilogramSquareMeters.of(0.035);
  private static final Voltage STEER_FRICTION_VOLTAGE = Volts.of(0.2);
  private static final Voltage DRIVE_FRICTION_VOLTAGE = Volts.of(0.2);

  public static final SwerveDrivetrainConstants DrivetrainConstants =
      new SwerveDrivetrainConstants()
          .withCANBusName(kCANBus.getName())
          .withPigeon2Id(CanIdConstants.PIGEON)
          .withPigeon2Configs(PIGEON_CONFIGS);

  private static final Distance FRONT_X = kWheelBase.div(2.0);
  private static final Distance BACK_X = kWheelBase.div(-2.0);
  private static final Distance LEFT_Y = kTrackWidth.div(2.0);
  private static final Distance RIGHT_Y = kTrackWidth.div(-2.0);

  private static final boolean STEER_MOTOR_INVERTED = false;
  private static final boolean ENCODER_INVERTED = false;

  private static final Angle FRONT_LEFT_ENCODER_OFFSET = Rotations.of(-0.35400390625);
  private static final Angle FRONT_RIGHT_ENCODER_OFFSET = Rotations.of(-0.3154296875);
  private static final Angle BACK_LEFT_ENCODER_OFFSET = Rotations.of(0.21044921875);
  private static final Angle BACK_RIGHT_ENCODER_OFFSET = Rotations.of(-0.21875);

  public static final SwerveModuleConstants<
          TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
      FrontLeft =
          moduleConstantsFactory(LF_TURN_GAINS, LF_FB_GAINS)
              .createModuleConstants(
              CanIdConstants.FRONT_LEFT_STEER,
              CanIdConstants.FRONT_LEFT_DRIVE,
              CanIdConstants.FRONT_LEFT_ENCODER,
              FRONT_LEFT_ENCODER_OFFSET,
              FRONT_X,
              LEFT_Y,
              INVERT_LEFT_SIDE,
              STEER_MOTOR_INVERTED,
              ENCODER_INVERTED);

  public static final SwerveModuleConstants<
          TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
      FrontRight =
          moduleConstantsFactory(RF_TURN_GAINS, RF_FB_GAINS)
              .createModuleConstants(
              CanIdConstants.FRONT_RIGHT_STEER,
              CanIdConstants.FRONT_RIGHT_DRIVE,
              CanIdConstants.FRONT_RIGHT_ENCODER,
              FRONT_RIGHT_ENCODER_OFFSET,
              FRONT_X,
              RIGHT_Y,
              INVERT_RIGHT_SIDE,
              STEER_MOTOR_INVERTED,
              ENCODER_INVERTED);

  public static final SwerveModuleConstants<
          TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
      BackLeft =
          moduleConstantsFactory(LB_TURN_GAINS, LB_FB_GAINS)
              .createModuleConstants(
              CanIdConstants.BACK_LEFT_STEER,
              CanIdConstants.BACK_LEFT_DRIVE,
              CanIdConstants.BACK_LEFT_ENCODER,
              BACK_LEFT_ENCODER_OFFSET,
              BACK_X,
              LEFT_Y,
              INVERT_LEFT_SIDE,
              STEER_MOTOR_INVERTED,
              ENCODER_INVERTED);

  public static final SwerveModuleConstants<
          TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
      BackRight =
          moduleConstantsFactory(RB_TURN_GAINS, RB_FB_GAINS)
              .createModuleConstants(
              CanIdConstants.BACK_RIGHT_STEER,
              CanIdConstants.BACK_RIGHT_DRIVE,
              CanIdConstants.BACK_RIGHT_ENCODER,
              BACK_RIGHT_ENCODER_OFFSET,
              BACK_X,
              RIGHT_Y,
              INVERT_RIGHT_SIDE,
              STEER_MOTOR_INVERTED,
              ENCODER_INVERTED);

  private TunerConstants() {}

  private static Slot0Configs steerGains(
      double kP, double kI, double kD, double kS, double kV, double kA) {
    return new Slot0Configs()
        .withKP(kP)
        .withKI(kI)
        .withKD(kD)
        .withKS(kS)
        .withKV(kV)
        .withKA(kA)
        .withStaticFeedforwardSign(StaticFeedforwardSignValue.UseClosedLoopSign);
  }

  private static Slot0Configs driveGains(
      double kP, double kI, double kD, double kS, double kV, double kA) {
    return new Slot0Configs().withKP(kP).withKI(kI).withKD(kD).withKS(kS).withKV(kV).withKA(kA);
  }

  public static Map<TuningMotorTarget, PidGains> createInitialPidGains() {
    EnumMap<TuningMotorTarget, PidGains> gains = new EnumMap<>(TuningMotorTarget.class);
    gains.put(TuningMotorTarget.LF_TURN, PidGains.fromSlot0(LF_TURN_GAINS));
    gains.put(TuningMotorTarget.LF_FB, PidGains.fromSlot0(LF_FB_GAINS));
    gains.put(TuningMotorTarget.RF_TURN, PidGains.fromSlot0(RF_TURN_GAINS));
    gains.put(TuningMotorTarget.RF_FB, PidGains.fromSlot0(RF_FB_GAINS));
    gains.put(TuningMotorTarget.LB_TURN, PidGains.fromSlot0(LB_TURN_GAINS));
    gains.put(TuningMotorTarget.LB_FB, PidGains.fromSlot0(LB_FB_GAINS));
    gains.put(TuningMotorTarget.RB_TURN, PidGains.fromSlot0(RB_TURN_GAINS));
    gains.put(TuningMotorTarget.RB_FB, PidGains.fromSlot0(RB_FB_GAINS));
    return gains;
  }

  private static SwerveModuleConstantsFactory<
          TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
      moduleConstantsFactory(Slot0Configs steerGains, Slot0Configs driveGains) {
    return new SwerveModuleConstantsFactory<
            TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>()
        .withDriveMotorGearRatio(DRIVE_GEAR_RATIO)
        .withSteerMotorGearRatio(STEER_GEAR_RATIO)
        .withCouplingGearRatio(COUPLE_RATIO)
        .withWheelRadius(WHEEL_RADIUS)
        .withSteerMotorGains(steerGains)
        .withDriveMotorGains(driveGains)
        .withSteerMotorClosedLoopOutput(STEER_CLOSED_LOOP_OUTPUT)
        .withDriveMotorClosedLoopOutput(DRIVE_CLOSED_LOOP_OUTPUT)
        .withSlipCurrent(SLIP_CURRENT)
        .withSpeedAt12Volts(kSpeedAt12Volts)
        .withDriveMotorType(DRIVE_MOTOR_TYPE)
        .withSteerMotorType(STEER_MOTOR_TYPE)
        .withFeedbackSource(STEER_FEEDBACK_TYPE)
        .withDriveMotorInitialConfigs(DRIVE_INITIAL_CONFIGS)
        .withSteerMotorInitialConfigs(STEER_INITIAL_CONFIGS)
        .withEncoderInitialConfigs(ENCODER_INITIAL_CONFIGS)
        .withSteerInertia(STEER_INERTIA)
        .withDriveInertia(DRIVE_INERTIA)
        .withSteerFrictionVoltage(STEER_FRICTION_VOLTAGE)
        .withDriveFrictionVoltage(DRIVE_FRICTION_VOLTAGE);
  }

  public static CommandSwerveDrivetrain createDrivetrain() {
    return new CommandSwerveDrivetrain(
        DrivetrainConstants, FrontLeft, FrontRight, BackLeft, BackRight);
  }

  public static class TunerSwerveDrivetrain extends SwerveDrivetrain<TalonFX, TalonFX, CANcoder> {
    public TunerSwerveDrivetrain(
        SwerveDrivetrainConstants drivetrainConstants, SwerveModuleConstants<?, ?, ?>... modules) {
      super(TalonFX::new, TalonFX::new, CANcoder::new, drivetrainConstants, modules);
    }

    public TunerSwerveDrivetrain(
        SwerveDrivetrainConstants drivetrainConstants,
        double odometryUpdateFrequency,
        SwerveModuleConstants<?, ?, ?>... modules) {
      super(
          TalonFX::new,
          TalonFX::new,
          CANcoder::new,
          drivetrainConstants,
          odometryUpdateFrequency,
          modules);
    }

    public TunerSwerveDrivetrain(
        SwerveDrivetrainConstants drivetrainConstants,
        double odometryUpdateFrequency,
        Matrix<N3, N1> odometryStandardDeviation,
        Matrix<N3, N1> visionStandardDeviation,
        SwerveModuleConstants<?, ?, ?>... modules) {
      super(
          TalonFX::new,
          TalonFX::new,
          CANcoder::new,
          drivetrainConstants,
          odometryUpdateFrequency,
          odometryStandardDeviation,
          visionStandardDeviation,
          modules);
    }
  }
}
