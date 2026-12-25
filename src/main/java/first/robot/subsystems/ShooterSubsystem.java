// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.subsystems;

import java.lang.classfile.ClassFile.ConstantPoolSharingOption;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.telemetry.Telemetry;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.EncoderConfig;
import com.revrobotics.spark.config.SparkMaxConfig;

import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.FeedbackSensor;

import org.wpilib.util.Alert;

import first.robot.utils.Constants;

public class ShooterSubsystem implements Mechanism {
  /** Creates a new RevShooterSubsystem. */
  public final SparkMax topMotor = new SparkMax(Constants.CanPortConstants.shooterCanPort, Constants.CANIDConstants.topShooterID, MotorType.kBrushless);
  public final SparkMax bottomMotor = new SparkMax(Constants.CanPortConstants.shooterCanPort, Constants.CANIDConstants.bottomShooterID , MotorType.kBrushless);
  public SparkClosedLoopController topController;

  public final Alert shooterAlert = new Alert(
      "Shooter Fault","",
      Alert.Level.HIGH);

  public boolean hubIsActive;

  public boolean isShooting;

  public boolean bypassShootInterlocks = true;

  private boolean stopShooter;

  public boolean isStopShooter() {
    return stopShooter;
  }

  public void setStopShooter(boolean stop) {
    stopShooter = stop;
  }

  private final double stoppedRPMLimit = 50;
  private int shooterRunning;
  private boolean shooterStuck;
  private boolean topReversed = true;
  private static final double minRPM = 500;
  private static final double maxRPM = 2500;
  private double manualSetTargetRPM = 1000;

  static final SparkMaxConfig topConfig = new SparkMaxConfig();
  static final SparkMaxConfig bottomConfig = new SparkMaxConfig();
  static final EncoderConfig topEncoderconfog=new EncoderConfig();

  public ShooterSubsystem() {

    {
      // // Configure basic settings of the intake motor
      topConfig
          .inverted(topReversed)
          .idleMode(IdleMode.kCoast)
          .openLoopRampRate(0.5)
          .closedLoopRampRate(1.5)
          .smartCurrentLimit(50);

      topConfig.closedLoop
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

      topMotor.configure(topConfig,
          ResetMode.kNoResetSafeParameters,
          PersistMode.kPersistParameters);

      bottomConfig
          .idleMode(IdleMode.kCoast)
          .follow(topMotor.getDeviceId(), false);

      bottomMotor.configure(bottomConfig,
          ResetMode.kNoResetSafeParameters,
          PersistMode.kPersistParameters);

      topController = topMotor.getClosedLoopController();

      topMotor.getEncoder().setPosition(0);
      bottomMotor.getEncoder().setPosition(0);

    }
  }

  public void periodic() {
    // This method will be called once per scheduler run

    if (Math.abs(topController.getSetpoint().get()) > .1)
      shooterRunning++;
    else
      shooterRunning = 0;

    shooterStuck = !isShooting && shooterRunning > 100 && !topVelocityInTolerance();

    if (shooterStuck)
      stopShooter();

  }

  public boolean topVelocityInTolerance() {
    return Math.abs(topController.getSetpoint().get() - topMotor.getEncoder().getVelocity().get()) < topController
        .getSetpoint().get()
        / 10;
  }

  public void runShooterAtVelocity() {
    topController.setSetpoint(manualSetTargetRPM, ControlType.kVelocity, ClosedLoopSlot.kSlot0);
  }

  public Command runShooterAtVelocityCommand() {
    return run(coroutine -> {
      while (!isStopShooter()) {
        runShooterAtVelocity();
        coroutine.yield();
      }
    }).named("Run Top at Velocity");
  }

  public void stopShooter() {
    topController.setSetpoint(0, ControlType.kVelocity, ClosedLoopSlot.kSlot0);
    topMotor.setThrottle(0);
  }

  public void setManualTargetVelocity(double RPM) {
    manualSetTargetRPM = RPM;
  }

  public void changeFinalTargetVelocity(double rpm) {
    manualSetTargetRPM += rpm;
    if (manualSetTargetRPM < minRPM)
      manualSetTargetRPM = minRPM;
    if (manualSetTargetRPM > maxRPM)
      manualSetTargetRPM = maxRPM;
  }

  public Command changeVelocityCommand(double rpminc) {
    return Command.noRequirements(coro -> changeFinalTargetVelocity(rpminc)).named("Change Shooter RPM");
  }

  public void runTopMotor(double power) {
    topMotor.setThrottle(power);
  }

  public Command jogShooterCommand(double power) {
    // implicitly require `this`
    return this.runRepeatedly(() -> runTopMotor(power))
        .whenCanceled(() -> stopShooter()).named("Jog Shooter");
  }

  public boolean shooterRunning() {
    return Math.abs(topMotor.getEncoder().getVelocity().get()) > stoppedRPMLimit;
  }

  public boolean bottomRunning() {
    return Math.abs(bottomMotor.getEncoder().getVelocity().get()) > stoppedRPMLimit;
  }

  public Command shooterStopCommand() {
    return run(coroutine -> {
      while (shooterRunning()) {
        stopShooter();
        coroutine.yield();
      }

    }).named("Stop Top Motor");
  }

  public Command stopShootersCommand() {
    return run(coroutine -> {
      while (bottomRunning() || shooterRunning()) {
        stopShooter();
        coroutine.yield();
      }
      setStopShooter(false);
    }).named("Stop Both Motors");
  }

  public void showTelemetry() {

    Telemetry.log("Top Position", topMotor.getEncoder().getPosition().get());
    Telemetry.log("Top Velocity", topMotor.getEncoder().getVelocity().get());
    Telemetry.log("Top Throttle", topMotor.getThrottle());
    Telemetry.log("Top Amps", topMotor.getOutputCurrent().get());
    Telemetry.log("Target RPM", manualSetTargetRPM);

    Telemetry.log("Bottom Position", bottomMotor.getEncoder().getPosition().get());
    Telemetry.log("Bottom Velocity", bottomMotor.getEncoder().getVelocity().get());
    Telemetry.log("Bottom Throttle", bottomMotor.getThrottle());
    Telemetry.log("Bottom Amps", bottomMotor.getOutputCurrent().get());
    Telemetry.log("Bottom Is Follower", bottomMotor.isFollower().get());
    Telemetry.log("Shooter Stuck", shooterStuck);
    Telemetry.log("Top At Speed", topVelocityInTolerance());
    Telemetry.log("Stop Shooter", isStopShooter());

  }
}
