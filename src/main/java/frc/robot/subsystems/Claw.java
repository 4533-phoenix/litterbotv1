// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.wpilibj.Compressor;
import edu.wpi.first.wpilibj.DoubleSolenoid;
import edu.wpi.first.wpilibj.PneumaticsModuleType;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.commands.ClawArmCommand;
import frc.robot.commands.ClawGrabberCommand;

public class Claw extends SubsystemBase {

  public static enum ClawArmPosition {
    Dropped,
    Lifted
  }

  protected Compressor claw_compressor;

  protected DoubleSolenoid claw_solenoid;
  protected boolean claw_solenoid_active = false;
  protected boolean claw_closed;

  protected ServoMotor claw_motor;
  protected boolean claw_motor_active = false;

  protected ArmFeedforward claw_feedforward;

  private static double h_out = 0.245;
  private static double v_out = 0.490;

  public static double DROP_POS = 0.12;
  public static double LIFT_POS = 0.68;

  /** Creates a new Claw. */
  public Claw(
      int sparkMaxCANID,
      PneumaticsModuleType pneumaticsModuleType,
      int forwardChannel,
      int reverseChannel) {
    this.claw_compressor = new Compressor(pneumaticsModuleType);
    this.claw_solenoid = new DoubleSolenoid(pneumaticsModuleType, forwardChannel, reverseChannel);
    this.claw_motor =
        new SparkMaxServoMotor(
            new SparkMax(sparkMaxCANID, MotorType.kBrushless),
            LIFT_POS,
            false,
            null,
            null,
            2.0,
            0.0,
            0.0);
    this.claw_feedforward = new ArmFeedforward(0.0, -1.0, 0.0);
    this.claw_closed = false;
  }

  public boolean isInState(ClawArmPosition state) {
    return (Math.abs(
            ((state == ClawArmPosition.Dropped) ? DROP_POS : LIFT_POS) - getEncoderOutput())
        < 0.1);
  }

  public Command makeCommand(ClawArmPosition state, boolean is_closed) {
    SequentialCommandGroup command = new SequentialCommandGroup();
    // If the claw isn't already in the required state (dropped or lifted)
    if (!isInState(state)) {
      command.addCommands(new ClawArmCommand(this, () -> state));
    }
    command.addCommands(new ClawGrabberCommand(this, () -> is_closed));
    return command;
  }

  public void activate(boolean motor, boolean solenoid) {
    claw_motor_active = motor;
    if (motor) {
      this.claw_motor.activate();
    } else {
      this.claw_motor.deactivate();
    }

    claw_solenoid_active = solenoid;
    if (solenoid) {
      this.claw_compressor.enableDigital();
    } else {
      this.claw_compressor.disable();
    }
  }

  public void activate() {
    activate(true, true);
  }

  public void deactivate() {
    activate(false, false);
  }

  public void dropClaw() {
    this.claw_motor.setTargetPosition(DROP_POS);
  }

  public void liftClaw() {
    this.claw_motor.setTargetPosition(LIFT_POS);
  }

  public void openClaw() {
    claw_closed = false;
  }

  public void closeClaw() {
    claw_closed = true;
  }

  public double getEncoderOutput() {
    return this.claw_motor.getEncoderPosition();
  }

  public double getMotorPower() {
    return this.claw_motor.getOutputPower();
  }

  public double getEncoderVelocity() {
    return this.claw_motor.getEncoderVelocity();
  }

  @Override
  public void periodic() {
    if (claw_motor_active) {
      // Add correction value to claw motor output

      // Recording some data here:
      // Arm Length = 0.3m
      // Claw Weight = ~2 lbs
      // Torque per volt = 0.217 N * m/v

      // Given this, we can determine that, in order
      // to keep the motor in equilibrium:
      // V = 18.8 * cos(theta)
      // where theta is the angle above the horizontal.

      // Convert encoder value into angle
      // The sensor outputs 0.245 when it is perfectly horizontal, and 0.490
      // when it is perfectly vertical.
      double angle =
          ((Math.PI / 2.0) / (v_out - h_out)) * (claw_motor.getEncoderPosition() - h_out);

      // Output +3 volts when horizontal, +0 volts when vertical
      // This helps counteract gravity

      // double voltage = -0.8 * Math.cos(angle);

      claw_motor.setPowerAdjust(claw_feedforward.calculate(angle, claw_motor.getEncoderVelocity()));

      claw_motor.periodic();

      SmartDashboard.putNumber("TargetPosition", claw_motor.getTargetPosition());
      SmartDashboard.putNumber("CalculatedAngle", angle);
    }

    if (claw_solenoid_active) {
      if (claw_closed) {
        claw_solenoid.set(DoubleSolenoid.Value.kForward);
      } else {
        claw_solenoid.set(DoubleSolenoid.Value.kReverse);
      }
    } else {
      claw_solenoid.set(DoubleSolenoid.Value.kOff);
    }
  }
}
