// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.subsystems;
import first.robot.utils.SD;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.util.Alert;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;

import first.robot.utils.Constants;

public class ArmSubsystem implements Mechanism {
  // Initialize arm SPARK. We will use open loop control for this.
  
  private SparkClosedLoopController armClosedLoopController;

  public static final double maxArmMotorRPM = 5700;

  public static final double maxUsableRPM = 4800;

  public static final double NET_GEAR_RATIO = 200;// 100:1 then 2:1

  public static final double DEGREES_PER_ENCODER_REV = 360 / NET_GEAR_RATIO;// 1.8

  public static final double RADIANS_PER_ENCODER_REV = UnitConversions.degreesToRadians(DEGREES_PER_ENCODER_REV);// .0314

  public static final double armConversionPositionFactor = RADIANS_PER_ENCODER_REV;

  public static final double armConversionVelocityFactor = armConversionPositionFactor / 60; //

  public static final double MAX_DEGREES_PER_SEC = DEGREES_PER_ENCODER_REV * maxUsableRPM / 60;// 288

  public static final double MAX_RADS_PER_SEC = UnitConversions.degreesToRadians(MAX_DEGREES_PER_SEC);// 5 approx
  public static final double MAX_RADS_PER_SEC_PER_SEC = UnitConversions.degreesToRadians(MAX_DEGREES_PER_SEC);// 5

  public static double kTrapVelocityRadPerSecond = UnitConversions.degreesToRadians(100);
  public static final double kTrapAccelerationRadPerSecSquared = UnitConversions.degreesToRadians(200);
 public SparkMax armMotor;
  
  public final Alert armAlert = new Alert(
      "Arm Fault","",
      Alert.Level.LOW);

  private boolean armReversed;

  public double targetPosition;

  public double getTargetPosition() {
    return targetPosition;
  }

  public void setTargetPosition(double target) {
    targetPosition = target;
  }

  public Command seTargetPositionCommand(double target){ 
    return run(coroutine -> setTargetPosition(target)).named("P");

  }

  public static final SparkMaxConfig armConfig = new SparkMaxConfig();

  /** Creates a new ArmSubsystem. */
  public ArmSubsystem() {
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

  armMotor= new SparkMax(Constants.CanPortConstants.armCanPort,Constants.CANIDConstants.armID, MotorType.kBrushless);
    {
      // // Configure basic settings of the arm motor
      armConfig
          .inverted(armReversed)
          .openLoopRampRate(0.5)
          .closedLoopRampRate(.5)
          .smartCurrentLimit(50);

      armConfig.closedLoop
          .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
          .p(0.00005)
          .i(0)
          .d(0)
          .outputRange(-1, 1);

      armConfig.closedLoop.maxMotion
          .cruiseVelocity(kTrapVelocityRadPerSecond)
          .maxAcceleration(kTrapAccelerationRadPerSecSquared)
          .allowedProfileError(1);

      armConfig.closedLoop.feedForward
          .kS(.2) // slot 0 by default
          .kV(2., ClosedLoopSlot.kSlot0) // slot 0 explicitly
          .kA(0)
          // .kG(.31) // Only use one of kG and kCos
          .kCos(.31)
          .kCosRatio(NET_GEAR_RATIO);

      // .sva(s, v, a, ClosedLoopSlot.kSlot1); // slot 1

    }
    armMotor.configure(armConfig,
        ResetMode.kNoResetSafeParameters,
        PersistMode.kPersistParameters);

    armClosedLoopController = armMotor.getClosedLoopController();

    armMotor.clearFaults();
  }

  /** Set the arm motor power in the range of [-1, 1]. */
  public void runArmMotor(double power) {
    armMotor.setThrottle(power);
  }

  public void stopArmMotor() {
    armMotor.setThrottle(0);
  }

  public void positionArm() {
    armClosedLoopController.setSetpoint(targetPosition, ControlType.kMAXMotionPositionControl,
        ClosedLoopSlot.kSlot0);
  }

  public Command positionArmCommand() {
    return run(coroutine -> {
      while (true) {
        positionArm();
        coroutine.yield();
      }
    }).named("Position Arm");
  }

  public Command jogArmCommand(double power) {
    return run(coroutine -> {
      while (Math.abs(power) > 0.05) {
        runArmMotor(power);
        coroutine.yield();
      }
      stopArmMotor();
    }).named("Jog Arm");
  }

  public double getArmCurrent() {
    return armMotor.getOutputCurrent().get();
  }


  public void periodic() {
  }

  public void showTelemetry() {

    SD.sd2("Arm Position", armMotor.getEncoder().getPosition().get());
    SD.sd2("Arm Velocity", armMotor.getEncoder().getVelocity().get());
    SD.sd2("Arm Throttle", armMotor.getThrottle());
    SD.sd2("Arm Amps", armMotor.getOutputCurrent().get());

  }

}
