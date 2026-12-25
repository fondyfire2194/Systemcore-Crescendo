// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.subsystems;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.util.Alert;
import first.robot.utils.Constants;

public class IntakeSubsystem implements Mechanism {
  // Initialize intake SPARK. We will use open loop control for this.
  public SparkMax intakeMotor = new SparkMax(Constants.CanPortConstants.intakeCanPort, Constants.CANIDConstants.intakeID, MotorType.kBrushless);
  private SparkClosedLoopController intakeClosedLoopController;
  private boolean stopIntake;

  public boolean isStopIntake() {
    return stopIntake;
  }

  public void setStopIntake(boolean stop) {
    stopIntake = stop;
  }

  public Command setRunIntakeCommand(boolean on) {
    return run(coroutine -> setStopIntake(on)).named("P");
  }

  public final Alert intakeAlert = new Alert("","",Alert.Level.HIGH);

  private boolean intakeReversed;
  private final double stoppedRPMLimit = 50;
  private final double intakeRPM = 3000;

  public static final SparkMaxConfig intakeConfig = new SparkMaxConfig();

  /** Creates a new IntakeSubsystem. */
  public IntakeSubsystem() {
    /*
     * Apply the appropriate configurations to the SPARKs.
     *
     * kResetSafeParameters is used to get the SPARK to a known state. This
     * is useful in case the SPARK is replaced.
     *
     * kPersistParameters is used to ensure the configuration is not lost when
     * the SPARK loses power. This is useful for power cycles that may occur
     * mid-operation.
     */

    {
      // // Configure basic settings of the intake motor
      intakeConfig
          .inverted(intakeReversed)
          .idleMode(IdleMode.kBrake)
          .openLoopRampRate(0.5)
          .closedLoopRampRate(.5)
          .smartCurrentLimit(50);

      intakeConfig.closedLoop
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
          .outputRange(-.5, .5, ClosedLoopSlot.kSlot1).feedForward
          // // kV is now in Volts, so we multiply by the nominal voltage (12V)
          .kV(12.0 / 5767, ClosedLoopSlot.kSlot0);

    }
    intakeMotor.configure(intakeConfig,
        ResetMode.kNoResetSafeParameters,
        PersistMode.kPersistParameters);

    intakeClosedLoopController = intakeMotor.getClosedLoopController();
    intakeMotor.clearFaults();
    setStopIntake(false);
  }

  /** Set the intake motor power in the range of [-1, 1]. */
  public void runIntakeMotor(double power) {
    intakeMotor.setThrottle(power);
  }

  public void stopIntakeMotor() {
    intakeMotor.setThrottle(0);
    setStopIntake(false);
    // runIntakeAtVelocity(0);
    // setRunIntake(false);
  }

  public Command jogIntakeCommand(double power) {
    // implicitly require `this`
    return this.runRepeatedly(() -> runIntakeMotor(power))
        .whenCanceled(() -> stopIntakeMotor()).named("Jog Intake");
  }

  public void runIntakeAtVelocity() {
    intakeClosedLoopController.setSetpoint(intakeRPM, ControlType.kVelocity, ClosedLoopSlot.kSlot0);
  }

  public void runIntakeAtVelocity(double rpm) {
    intakeClosedLoopController.setSetpoint(rpm, ControlType.kVelocity, ClosedLoopSlot.kSlot0);
  }

  public Command runIntakeAtVelocityCommand() {
    return run(coroutine -> {
      while (!isStopIntake()) {
        runIntakeAtVelocity();
        coroutine.yield();
      }
  
    }).named("Run Intake");
  }

  // public Command runIntakeAtVelocityCommand() {
  // return Command.noRequirements(coroutine -> {
  // coroutine.fork(runIntakeAtVelocityCommand());
  // while (isRunIntake()) {
  // coroutine.yield();
  // }
  // stopIntakeMotor();
  // setRunIntake(false);
  // }).named("Intake To Transfer Switch");
  // }

  public Command intakeStopCommand() {
    return run(coroutine -> {
      while (intakeRunning()) {
        stopIntakeMotor();
        setStopIntake(true);
        coroutine.yield();
      }
      setStopIntake(false);
    }).named("Stop Intake");
  }

  public double getIntakeCurrent() {
    return intakeMotor.getOutputCurrent().get();
  }

  public boolean intakeRunning() {
    return Math.abs(intakeMotor.getEncoder().getVelocity().get()) > stoppedRPMLimit;
  }

  public void periodic() {
  }

  public void showTelemetry() {

    Telemetry.log("Intake Position", intakeMotor.getEncoder().getPosition().get());
    Telemetry.log("Intake Velocity", intakeMotor.getEncoder().getVelocity().get());
    Telemetry.log("Intake Throttle", intakeMotor.getThrottle());
    Telemetry.log("Intake Amps", intakeMotor.getOutputCurrent().get());
    Telemetry.log("Intake Stop", isStopIntake());
    Telemetry.log("Intake Running", intakeRunning());

    

  }

}
