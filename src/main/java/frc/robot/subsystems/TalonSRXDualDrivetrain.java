// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.ctre.phoenix.motorcontrol.TalonSRXControlMode;
import com.ctre.phoenix.motorcontrol.can.TalonSRX;
import edu.wpi.first.wpilibj.RobotController;

public class TalonSRXDualDrivetrain extends DualDrivetrain {

  // motor3 and motor 4 are (software) slaves of motor1 and motor2 respectively.
  // (Supposedly there is a way to implement this in hardware, but applying the
  // same voltage to both achieves the same result)
  private final TalonSRX motor1;
  private final TalonSRX motor2;
  private final TalonSRX motor3;
  private final TalonSRX motor4;

  /** Creates a new TalonSRXDualDrivetrain. */
  public TalonSRXDualDrivetrain(int motor1CAN, int motor2CAN, int motor3CAN, int motor4CAN) {
    motor1 = new TalonSRX(motor1CAN);
    motor2 = new TalonSRX(motor2CAN);
    motor3 = new TalonSRX(motor3CAN);
    motor4 = new TalonSRX(motor4CAN);

    motor1.setInverted(false);
    motor3.setInverted(false);
    motor2.setInverted(true);
    motor4.setInverted(true);
  }

  @Override
  protected void setVoltage(int wheel, double v) {
    double battery_voltage = RobotController.getBatteryVoltage();
    // Since motor.set takes a percentage of the battery's voltage, we use the current
    // voltage and the voltage we want to determine the percentage to set.
    switch (wheel) {
      case 1:
        motor1.set(TalonSRXControlMode.PercentOutput, v / battery_voltage);
        motor3.set(TalonSRXControlMode.PercentOutput, v / battery_voltage);
        break;
      case 2:
        motor2.set(TalonSRXControlMode.PercentOutput, v / battery_voltage);
        motor4.set(TalonSRXControlMode.PercentOutput, v / battery_voltage);
        break;
    }
  }
}
