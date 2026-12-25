// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.subsystems;

import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLimitSwitch;
import com.revrobotics.spark.SparkLowLevel.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.LimitSwitchConfig;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.LimitSwitchConfig.Behavior;
import com.revrobotics.spark.config.LimitSwitchConfig.Type;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.util.Alert;
import first.robot.utils.Constants;

public class TransferSubsystem implements Mechanism {
  // Initialize transfer SPARK. We will use open loop control for this.
  public SparkMax transferMotor = new SparkMax(Constants.CanPortConstants.transferCanPort,
      Constants.CANIDConstants.transferID, MotorType.kBrushless);
  private SparkClosedLoopController transferClosedLoopController;

  public SparkLimitSwitch m_limitSwitch;

  public final Alert transferAlert = new Alert(
      "Transfer Fault", "",
      Alert.Level.HIGH);

  private boolean transferReversed = true;

  private boolean stopTransfer;

  public boolean isStopTransfer() {
    return stopTransfer;
  }

  public void setStopTransfer(boolean stop) {
    stopTransfer = stop;
  }

  public static final SparkMaxConfig transferConfig = new SparkMaxConfig();

  public static final LimitSwitchConfig fwdStopConfig = new LimitSwitchConfig();
  public static final LimitSwitchConfig fwdRunConfig = new LimitSwitchConfig();
  // public static final LimitSwitchConfig activeConfig = new LimitSwitchConfig();

  private final double stoppedRPMLimit = 50;
  private final double transferRPM = 5000;

  /** Creates a new TransferSubsystem. */
  public TransferSubsystem() {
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
    m_limitSwitch = transferMotor.getForwardLimitSwitch();

    fwdRunConfig
        .forwardLimitSwitchType(Type.kNormallyOpen)
        .forwardLimitSwitchTriggerBehavior(Behavior.kKeepMovingMotor);

    fwdStopConfig
        .forwardLimitSwitchType(Type.kNormallyOpen)
        .forwardLimitSwitchTriggerBehavior(Behavior.kStopMovingMotor);

    // // Configure basic settings of the transfer motor
    transferConfig
        .inverted(transferReversed)
        .idleMode(IdleMode.kBrake)
        .openLoopRampRate(0.5)
        .closedLoopRampRate(.5)
        .smartCurrentLimit(55);

    transferConfig.closedLoop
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

    transferConfig.limitSwitch.apply(fwdRunConfig);

    transferMotor.configure(transferConfig,
        ResetMode.kNoResetSafeParameters,
        PersistMode.kPersistParameters);

    transferClosedLoopController = transferMotor.getClosedLoopController();
    setStopTransfer(false);
    transferMotor.clearFaults();

    configStopMovingBehavior();

  }

  public boolean noteAtTransfer() {
    return m_limitSwitch.isPressed().get();
  }

  /** Set the transfer motor power in the range of [-1, 1]. */
  public void runTransferMotor(double power) {
    transferMotor.setThrottle(power);
  }

  public Command jogTransferCommand(double power) {
    // implicitly require `this`
    return this.runRepeatedly(() -> runTransferMotor(power))
        .whenCanceled(() -> stopTransferMotor()).named("Jog Transfer");
  }

  public void stopTransferMotor() {
    transferMotor.setThrottle(0);
    // setRunTransfer(false);
  }

  public void runTransferAtVelocity() {
    transferClosedLoopController.setSetpoint(transferRPM, ControlType.kVelocity, ClosedLoopSlot.kSlot0);
  }

  public void runTransferAtVelocity(double rpm) {
    transferClosedLoopController.setSetpoint(rpm, ControlType.kVelocity, ClosedLoopSlot.kSlot0);
  }

  public Command runTransferAtVelocityCommand() {
    return run(coroutine -> {
      while (!isStopTransfer()) {
        runTransferAtVelocity();
        coroutine.yield();
      }

    }).named("Run Transfer at Velocity ");
  }

  public double getTransferCurrent() {
    return transferMotor.getOutputCurrent().get();
  }

  public boolean transferRunning() {
    return Math.abs(transferMotor.getEncoder().getVelocity().get()) > stoppedRPMLimit;
  }

  public Command transferStopCommand() {
    return run(coroutine -> {
      while (transferRunning()) {
        stopTransferMotor();
        setStopTransfer(true);
        coroutine.yield();
      }
      setStopTransfer(false);
    }).named("Stop Transfer");
  }

  public void periodic() {

  }

  private Behavior getSwitchBehavior() {
    return transferMotor.configAccessor.limitSwitch.getForwardLimitSwitchTriggerBehavior();
  }

  public REVLibError configKeepMovingBehavior() {
    // activeConfig.apply(fwdRunConfig);
    transferConfig.apply(fwdRunConfig);
    return transferMotor.configure(transferConfig, ResetMode.kNoResetSafeParameters,
        PersistMode.kNoPersistParameters);
  }

  public Command configKeepMovingBehaviorCommand() {
    return Command.noRequirements(coro -> configKeepMovingBehavior()).named("Keep Moving Behavior");
  }

  public REVLibError configStopMovingBehavior() {
    // activeConfig.apply(fwdStopConfig);
    transferConfig.apply(fwdStopConfig);
    return transferMotor.configure(transferConfig, ResetMode.kNoResetSafeParameters,
        PersistMode.kNoPersistParameters);
  }

  public Command configStopMovingBehaviorCommand() {
    return Command.noRequirements(coro -> configStopMovingBehavior()).named("Stop Movng Behavior");
  }

  public void showTelemetry() {

    Telemetry.log("Transfer Position", transferMotor.getEncoder().getPosition().get());
    Telemetry.log("Transfer Velocity", transferMotor.getEncoder().getVelocity().get());
    Telemetry.log("Transfer Throttle", transferMotor.getThrottle());
    Telemetry.log("Transfer Amps", transferMotor.getOutputCurrent().get());

    Telemetry.log("Note At Transfer", noteAtTransfer());
    Telemetry.log("Transfer Stop", isStopTransfer());
    Telemetry.log("Transfer Running", transferRunning());

    Telemetry.log("LS Behavior", getSwitchBehavior().toString());
    Telemetry.log("LSBEHNUM", getSwitchBehavior().value);

  }
}
