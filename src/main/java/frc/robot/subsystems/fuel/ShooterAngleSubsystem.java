package frc.robot.subsystems.fuel;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

/** Controls the shooter angle actuator with semantic extend/retract commands. */
public class ShooterAngleSubsystem extends SubsystemBase {
  public enum Motion {
    STOPPED,
    EXTENDING_LOWER_ANGLE,
    RETRACTING_HIGHER_ANGLE
  }

  private final ShooterAngleIO io;
  private final ShooterAngleIO.Inputs inputs = new ShooterAngleIO.Inputs();
  private Motion motion = Motion.STOPPED;

  public ShooterAngleSubsystem(ShooterAngleIO io) {
    this.io = io;
    applyMotion();
  }

  public void beginLoweringAngle() {
    setMotion(inputs.fullyExtended ? Motion.STOPPED : Motion.EXTENDING_LOWER_ANGLE);
  }

  public void beginRaisingAngle() {
    setMotion(inputs.fullyRetracted ? Motion.STOPPED : Motion.RETRACTING_HIGHER_ANGLE);
  }

  public void stop() {
    setMotion(Motion.STOPPED);
  }

  public Motion getMotion() {
    return motion;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);

    if (!DriverStation.isTeleopEnabled() && motion != Motion.STOPPED) {
      stop();
    } else if ((motion == Motion.EXTENDING_LOWER_ANGLE && inputs.fullyExtended)
        || (motion == Motion.RETRACTING_HIGHER_ANGLE && inputs.fullyRetracted)) {
      stop();
    }

    SmartDashboard.putString("Fuel/ShooterAngle/Motion", motion.name());
    SmartDashboard.putBoolean("Fuel/ShooterAngle/HardwareBound", inputs.hardwareBound);
    SmartDashboard.putBoolean("Fuel/ShooterAngle/FullyExtended", inputs.fullyExtended);
    SmartDashboard.putBoolean("Fuel/ShooterAngle/FullyRetracted", inputs.fullyRetracted);
    SmartDashboard.putNumber("Fuel/ShooterAngle/Position", inputs.position);
    SmartDashboard.putNumber(
        "Fuel/ShooterAngle/CommandedPosition", inputs.commandedPosition);
    SmartDashboard.putNumber(
        "Fuel/ShooterAngle/CANcoderAbsoluteRotations", inputs.absolutePositionRotations);
  }

  private void setMotion(Motion newMotion) {
    motion = newMotion;
    applyMotion();
  }

  private void applyMotion() {
    switch (motion) {
      case EXTENDING_LOWER_ANGLE -> io.extend();
      case RETRACTING_HIGHER_ANGLE -> io.retract();
      case STOPPED -> io.stop();
    }
  }
}
