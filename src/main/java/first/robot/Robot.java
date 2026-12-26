// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.framework.OpModeRobot;
import org.wpilib.hardware.bus.CANBusMode;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.system.RobotController;

import first.robot.subsystems.Drivetrain;
import first.robot.subsystems.IntakeSubsystem;
import first.robot.subsystems.ShooterSubsystem;
import first.robot.subsystems.TransferSubsystem;

/**
 * The methods in this class are called automatically as described in the
 * OpModeRobot documentation.
 * OpMode classes anywhere in the package (or sub-packages) where this class is
 * located are
 * automatically registered to display in the Driver Station. If you change the
 * name of this class
 * or the package after creating this project, you must also update the
 * Main.java file in the
 * project.
 */
public class Robot extends OpModeRobot {

//   public TransferSubsystem transfer = new TransferSubsystem();
//   public IntakeSubsystem intake = new IntakeSubsystem();
//   public ShooterSubsystem shooter = new ShooterSubsystem();
public Drivetrain drivetrain = new Drivetrain();
  public CommandGamepad driverController = new CommandGamepad(0);

  // public Trigger startTransfer = new Trigger(() ->
  // DriverStationBackend.isTeleopEnabled() && transfer.isRunTransfer());

  public Robot() {
    /**
     * This function is run when the robot is first started up and should be used
     * for any
     * initialization code.
     */

    super(0.02);

    RobotController.setCANBusMode(CANPort.CAN_S0, CANBusMode.CLASSIC);
    CANBusMode canBusModeS0 = RobotController.getCANBusMode(CANPort.CAN_S0);
    
 RobotController.setCANBusMode(CANPort.CAN_S2, CANBusMode.CLASSIC);
    CANBusMode canBusModeS2 = RobotController.getCANBusMode(CANPort.CAN_S2);


    RobotController.setCANBusMode(CANPort.CAN_S1, CANBusMode.FD_5M);
    CANBusMode canBusModeS1 = RobotController.getCANBusMode(CANPort.CAN_S1);

  }

  @Override
  public void publishOpModes() {
    // TODO Auto-generated method stub
    super.publishOpModes();
  }

  /** This function is called exactly once when the DS first connects. */
  @Override
  public void driverStationConnected() {
  }

  /**
   * This function is called periodically anytime when no opmode is selected,
   * including when the Driver Station is disconnected.
   */
  @Override
  public void nonePeriodic() {
    // transfer.showTelemetry();
    // intake.showTelemetry();
    drivetrain.showTelemetry();

  }

  

}