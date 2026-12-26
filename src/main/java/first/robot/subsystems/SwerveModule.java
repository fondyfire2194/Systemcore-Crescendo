// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.subsystems;

import org.wpilib.math.controller.PIDController;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.controller.SimpleMotorFeedforward;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.telemetry.Telemetry;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.SparkMax;

import first.robot.utils.Constants;
import first.robot.utils.SwerveModuleConstants;

/**
 * 
 * Rev has removed the position and velocity conversion methods and now
 * internally uses revolutions for distance
 * and RPM for velocity
 * 
 * 
 * 
 * SwerveModule
 */

public class SwerveModule {

        private static final double MODULE_MAX_ANGULAR_VELOCITY = Drivetrain.MAX_ANGULAR_VELOCITY;
        private static final double MODULE_MAX_ANGULAR_ACCELERATION = 2 * Math.PI; // radians per second squared

        private final SparkMax driveMotor;
        private final SparkMax turningMotor;

        private final SparkMaxConfig driveConfig;

        private final SparkMaxConfig angleConfig;

        private boolean driveReversed;
        private int moduleNumber;

        // Gains are for example purposes only - must be determined for your own robot!
        private final PIDController drivePIDController = new PIDController(1, 0, 0);

        // Gains are for example purposes only - must be determined for your own robot!
        private final ProfiledPIDController turningPIDController = new ProfiledPIDController(
                        1,
                        0,
                        0,
                        new TrapezoidProfile.Constraints(
                                        MODULE_MAX_ANGULAR_VELOCITY, MODULE_MAX_ANGULAR_ACCELERATION));

        // Gains are for example purposes only - must be determined for your own robot!
        private final SimpleMotorFeedforward driveFeedforward = new SimpleMotorFeedforward(1, 3);
        private final SimpleMotorFeedforward turnFeedforward = new SimpleMotorFeedforward(1, 0.5);

        /**
         * Constructs a SwerveModule with a drive motor, turning motor.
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
        public SwerveModule(
                        SwerveModuleConstants moduleConstants) {

                driveMotor = new SparkMax(moduleConstants.driveCanPort, moduleConstants.driveMotorID,
                                MotorType.kBrushless);
                turningMotor = new SparkMax(moduleConstants.angleCanPort, moduleConstants.angleMotorID,
                                MotorType.kBrushless);

                driveConfig = new SparkMaxConfig();
                angleConfig = new SparkMaxConfig();
                driveReversed = moduleConstants.driveReversed;
                moduleNumber = moduleConstants.moduleNmber;

                {
                        // // Configure basic settings of the intake motor
                        driveConfig
                                        .inverted(driveReversed)
                                        .idleMode(IdleMode.kCoast)
                                        .openLoopRampRate(0.5)
                                        .closedLoopRampRate(.25)
                                        .smartCurrentLimit(50);

                        driveConfig.closedLoop
                                        .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
                                        // // Set PID values for speed control. We don't need to pass a closed loop
                                        // // slot, as it will default to slot 0.
                                        .p(0.00005)
                                        .i(0)
                                        .d(0)
                                        .outputRange(-1, 1)
                                        .p(0.072, ClosedLoopSlot.kSlot1)
                                        .i(0, ClosedLoopSlot.kSlot1)
                                        .d(0, ClosedLoopSlot.kSlot1)
                                        // .positionWrappingInputRange(-Math.PI, Math.PI)
                                        .outputRange(-.5, .5, ClosedLoopSlot.kSlot1).feedForward
                                        // // kV is now in Volts, so we multiply by the nominal voltage (12V)
                                        .kV(12.0 / 5767, ClosedLoopSlot.kSlot0);

                }

                {
                        // // Configure basic settings of the intake motor
                        angleConfig
                                        .inverted(false)
                                        .idleMode(IdleMode.kCoast)
                                        .openLoopRampRate(0.5)
                                        .closedLoopRampRate(.25)
                                        .smartCurrentLimit(50);
                        angleConfig.closedLoop
                                        .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
                                        // // Set PID values for speed control. We don't need to pass a closed loop
                                        // // slot, as it will default to slot 0.
                                        .p(0.00005)
                                        .i(0)
                                        .d(0)
                                        .outputRange(-1, 1)
                                        .p(.15, ClosedLoopSlot.kSlot1)
                                        .i(0, ClosedLoopSlot.kSlot1)
                                        .d(0, ClosedLoopSlot.kSlot1)
                                         .positionWrappingInputRange(-Math.PI, Math.PI)
                                        .positionWrappingEnabled(true)
                                        .outputRange(-.25, .25, ClosedLoopSlot.kSlot1)

                                                        .feedForward
                                        // // kV is now in Volts, so we multiply by the nominal voltage (12V)
                                        .kV(12.0 / 5767, ClosedLoopSlot.kSlot0);

                        // angleEncoder.setPosition(0);

                }

                // Limit the PID Controller's input range between -pi and pi and set the input
                // to be continuous.
                turningPIDController.enableContinuousInput(-Math.PI, Math.PI);

                driveMotor.configure(driveConfig,
                                ResetMode.kNoResetSafeParameters,
                                PersistMode.kPersistParameters);

                turningMotor.configure(angleConfig,
                                ResetMode.kNoResetSafeParameters,
                                PersistMode.kPersistParameters);
        }

        /**
         * Returns the current position of the module.
         *
         * @return The current position of the module.
         */
        public SwerveModulePosition getPosition() {
                return new SwerveModulePosition(
                                driveMotor.getEncoder().getPosition().get() / Constants.SwerveConstants.driveGearRatio,
                                  new Rotation2d((turningMotor.getEncoder().getPosition().get()*2 *Math.PI )
                                                / Constants.SwerveConstants.angleGearRatio));
        }

        /**
         * Returns the current velocity of the module.
         *
         * @return The current velocity of the module.
         */
        public SwerveModuleVelocity getVelocity() {
                return new SwerveModuleVelocity(
                                driveMotor.getEncoder().getVelocity().get()
                                                / (Constants.SwerveConstants.driveGearRatio * 60),
                                new Rotation2d((turningMotor.getEncoder().getPosition().get()*2 *Math.PI )
                                                / Constants.SwerveConstants.angleGearRatio));
        }

        /**
         * Sets the desired velocity for the module.
         *
         * @param desiredVelocity Desired velocity.
         */
        public void setDesiredVelocity(SwerveModuleVelocity desiredVelocity) {
                var encoderRotation = new Rotation2d(turningMotor.getEncoder().getPosition().get()/Constants.SwerveConstants.angleGearRatio);

                // Optimize the desired velocity to avoid spinning further than 90 degrees, then
                // scale velocity
                // by cosine of angle error. This scales down movement perpendicular to the
                // desired direction of
                // travel that can occur when modules change directions. This results in
                // smoother driving.
                SwerveModuleVelocity velocity = desiredVelocity.optimize(encoderRotation).cosineScale(encoderRotation);

                // Calculate the drive output from the drive PID controller and feedforward.

                // final double driveOutput =
                // drivePIDController.calculate(driveMotor.getEncoder().getVelocity().get(),
                // velocity.velocity/Constants.SwerveConstants.driveConversionVelocityFactor)
                // + driveFeedforward.calculate(desiredVelocity.velocity);

                final double driveOutputVolts = 12. * velocity.velocity / Constants.SwerveConstants.kmaxSpeed;

                // Calculate the turning motor output from the turning PID controller and
                // feedforward.
                final double turnOutput = turningPIDController.calculate(turningMotor.getEncoder().getPosition().get(),
                                velocity.angle.getRadians())
                                + turnFeedforward.calculate(turningPIDController.getSetpoint().velocity);

                driveMotor.setVoltage(driveOutputVolts);
                turningMotor.setVoltage(turnOutput);
        }

        public void resetDrivePosition() {
                driveMotor.getEncoder().setPosition(0);
        }

        public void resetAngle(){
        turningMotor.getEncoder().setPosition(0);
        }

        public void showTelemetry() {
                Telemetry.log("Modules/" + String.valueOf(moduleNumber) + " Drive Position", getPosition().distance);
                Telemetry.log("Modules/" + String.valueOf(moduleNumber) + " Angle", getPosition().angle.getDegrees());

        }
}
