// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.opmodes.utilities;

import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Utility;

import first.robot.Robot;

@Utility(name = "Intake & Transfer Test", group = "Group 1")
public class TransferAndIntakeTest extends PeriodicOpMode {
        private final Robot robot;

        public Command intakeNoteToTransferSwitch() {
                return Command.noRequirements(coroutine -> {
                        coroutine.fork(robot.intake.runIntakeAtVelocityCommand());
                        coroutine.fork(robot.transfer.runTransferAtVelocityCommand());
                        robot.transfer.configStopMovingBehavior();
                        while (!robot.transfer.noteAtTransfer()) {
                                coroutine.yield();
                        }
                        robot.transfer.stopTransferMotor();
                        robot.intake.stopIntakeMotor();
                        // robot.transfer.configKeepMovingBehavior();
                }).named("Intake To Transfer Switch");
        }

        /** The Robot instance is passed into the opmode via the constructor. */
        public TransferAndIntakeTest(Robot robot) {

                this.robot = robot;

                robot.driverController.leftBumper()
                                .whileTrue(robot.transfer.jogTransferCommand(.2));

                robot.driverController.rightBumper()
                                .whileTrue(robot.transfer.jogTransferCommand(-.2));

                robot.driverController.faceUp()
                                .onTrue(robot.transfer.runTransferAtVelocityCommand());

                robot.driverController.faceDown()
                                .onTrue(robot.transfer.transferStopCommand());

                robot.driverController.leftTrigger()
                                .whileTrue(robot.intake.jogIntakeCommand(.2));

                robot.driverController.rightTrigger()
                                .whileTrue(robot.intake.jogIntakeCommand(-.2));

                robot.driverController.faceLeft()
                                .onTrue(robot.intake.runIntakeAtVelocityCommand());

                robot.driverController.faceRight()
                                .onTrue(robot.intake.intakeStopCommand());

                robot.driverController.dpadUp().onTrue(robot.transfer.configKeepMovingBehaviorCommand());

                robot.driverController.dpadDown().onTrue(robot.transfer.configStopMovingBehaviorCommand());


                robot.driverController.dpadLeft().onTrue(intakeNoteToTransferSwitch());

        }

        @Override
        public void disabledPeriodic() {
                /* Called periodically (on every DS packet) while the robot is disabled. */
                // Scheduler.getDefault().run();
                robot.transfer.showTelemetry();
                robot.intake.showTelemetry();
                robot.intake.setStopIntake(true);
                robot.transfer.setStopTransfer(true);
        }

        @Override
        public void start() {
                /* Called once when the robot is enabled. */
                robot.intake.setDefaultCommand(robot.intake.intakeStopCommand());
                robot.transfer.setDefaultCommand(robot.transfer.transferStopCommand());
        }

        @Override
        public void periodic() {

                Scheduler.getDefault().run();

                robot.transfer.showTelemetry();
                robot.intake.showTelemetry();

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
                robot.transfer.setStopTransfer(true);
                robot.intake.setStopIntake(true);

        }

        @Override
        public void close() {

                Scheduler.getDefault().cancelAll();
                /*
                 * Called when the opmode is de-selected / no additional methods will be called.
                 */
        }

}
