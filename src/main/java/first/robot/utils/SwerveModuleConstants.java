package first.robot.utils;

import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.geometry.Rotation2d;

public class SwerveModuleConstants {
  public final int moduleNmber;
  public final CANPort driveCanPort;
  public final CANPort angleCanPort;
  public final CANPort cancoderCanPort;
  public final int driveMotorID;
  public final int angleMotorID;
  public final int canCoderID;
  public final Rotation2d angleOffset;
  public final boolean driveReversed;

  /**
   * Swerve Module Constants to be used when creating swerve modules.
   * 
   * @param modulenumber
   * @param driveCanPort
   * @param angleCanPort
   * @param cancoderCanPort
   * @param driveMotorID
   * @param angleMotorID
   * @param canCoderID
   * @param angleOffset
   * @param driveReversed
   */
  public SwerveModuleConstants(
      int moduleNumber,
      CANPort driveCanPort, CANPort angleCanPort, CANPort cancoderCanPort, 
      int driveMotorID,int angleMotorID, int cancoderID,
      Rotation2d angleOffset, boolean driveReversed) {
    this.moduleNmber = moduleNumber;
    this.driveCanPort = driveCanPort;
    this.angleCanPort = angleCanPort;
    this.cancoderCanPort = cancoderCanPort;
    this.driveMotorID = driveMotorID;
    this.angleMotorID = angleMotorID;
    this.canCoderID = cancoderID;
    this.angleOffset = angleOffset;
    this.driveReversed = driveReversed;
  }
}