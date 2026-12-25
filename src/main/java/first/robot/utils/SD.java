// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.utils;

import org.wpilib.telemetry.Telemetry;
import org.wpilib.tunable.Tunable;
import org.wpilib.tunable.Selectable;

/** Add your docs here. */

public class SD {

   public static void sd3(String name, double number) {
    double temp = 1000;
    double temp1 = Math.round(number * temp);
    Telemetry.log(name, temp1 / temp);
  }


  public static void sd2(String name, double number) {
    double temp = 100;
    double temp1 = Math.round(number * temp);
    Telemetry.log(name, temp1 / temp);
  }

  public static void sd1(String name, double number) {
    double temp = 10;
    double temp1 = Math.round(number * temp);
    Telemetry.log(name, temp1 / temp);
  }

  public static void sd(String name, double number) {
    Telemetry.log(name, number);
  }

}
