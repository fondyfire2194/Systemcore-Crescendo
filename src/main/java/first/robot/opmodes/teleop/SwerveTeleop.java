// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.opmodes.teleop;

import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Teleop;
import org.wpilib.system.Timer;

import first.robot.Robot;

@Teleop(name = "Swerve Teleop", group = "Group 1")
public class SwerveTeleop extends PeriodicOpMode {
  private final Robot robot;

  // public Command intakeNoteToTransferSwitch() {
  //   return Command.noRequirements(coroutine -> {
  //     coroutine.fork(robot.intake.runIntakeAtVelocityCommand());
  //     coroutine.fork(robot.transfer.runTransferAtVelocityCommand());
  //     robot.transfer.configStopMovingBehavior();
  //     while (!robot.transfer.noteAtTransfer()) {
  //       coroutine.yield();
  //     }
  //     robot.transfer.stopTransferMotor();
  //     robot.intake.stopIntakeMotor();
  //   }).named("Intake To Transfer Switch");
  // }

  // private Timer shootTimer = new Timer();

  // public Command shootNote(double secs) {
  //   return Command.noRequirements(coroutine -> {
  //     coroutine.fork(robot.shooter.runShooterAtVelocityCommand());
  //     shootTimer.reset();
  //     shootTimer.start();
  //     robot.transfer.configKeepMovingBehavior();
  //     while (!shootTimer.hasElapsed(secs)) {
  //       if (robot.shooter.topVelocityInTolerance())
  //         robot.transfer.runTransferAtVelocity();
  //       coroutine.yield();
  //     }
  //     robot.transfer.stopTransferMotor();

  //   }).named("Intake To Transfer Switch");

//  }

  /** The Robot instance is passed into the opmode via the constructor. */
  public SwerveTeleop(Robot robot) {
    this.robot = robot;

    // robot.driverController.leftBumper()
    //     .whileTrue(robot.shooter.jogShooterCommand(.2));

    // robot.driverController.rightBumper()
    //     .whileTrue(robot.shooter.jogShooterCommand(-.2));

    // robot.driverController.faceUp()
    //     .onTrue(robot.shooter.runShooterAtVelocityCommand());

    // robot.driverController.faceDown()
    //     .onTrue(robot.shooter.shooterStopCommand());

    // robot.driverController.leftTrigger().whileTrue(robot.intake.jogIntakeCommand(.2));

    // robot.driverController.rightTrigger().whileTrue(robot.intake.jogIntakeCommand(-.2));

    // robot.driverController.faceLeft().whileTrue(robot.transfer.jogTransferCommand(.2));

    // robot.driverController.faceRight().whileTrue(robot.transfer.jogTransferCommand(-.2));

    // robot.driverController.dpadRight().onTrue(intakeNoteToTransferSwitch());

    // robot.driverController.dpadLeft().onTrue(shootNote(5));

    // robot.driverController.dpadUp().onTrue(robot.shooter.changeVelocityCommand(100));

    // robot.driverController.dpadDown().onTrue(robot.shooter.changeVelocityCommand(-100));

  }

  @Override
  public void disabledPeriodic() {
    /* Called periodically (on every DS packet) while the robot is disabled. */
   // robot.shooter.setStopShooter(true);
    Scheduler.getDefault().run();
    //robot.shooter.showTelemetry();

  }

  @Override
  public void start() {
    /* Called once when the robot is enabled. */
    Scheduler.getDefault().cancelAll();
    //robot.shooter.setDefaultCommand(robot.shooter.stopShootersCommand());
  }

  @Override
  public void periodic() {
    Scheduler.getDefault().run();

    //robot.shooter.showTelemetry();

    /*
     * Called periodically
     * 
     * 
     * (set time interval) while the robot is enabled.
     */
  }

  @Override
  public void end() {
    /* Called when the robot is disabled (after previously being enabled). */

    Scheduler.getDefault().cancelAll();
  }

  @Override
  public void close() {

    Scheduler.getDefault().cancelAll();
    /*
     * Called when the opmode is de-selected / no additional methods will be called.
     */
  }

}
