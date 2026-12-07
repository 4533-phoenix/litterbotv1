// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

public abstract class DualDrivetrain extends SubsystemBase {

  boolean activated = false;

  // Motor diagram
  //
  //    1 R 2
  //      R
  //      R
  // (3)1 R 2(4)

  // DualDriveTrain only has (or needs) two motors, one on each side of the robot
  protected abstract void setVoltage(int wheel, double v);

  // A positive rotation should turn it right
  // A negative rotation should turn it left
  public void setDriveTrain(double fwd, double rot) {
    if (activated) {

      // Calculate base voltage for both sides
      double left = fwd + rot;
      double right = fwd - rot;

      // Apply normalization to either side
      // Other examples compare against 1.0, but since we are using voltages,
      // (not in a range of [-1.0, 1.0]) we will compare against the forward
      // voltage.
      /*if (Math.abs(left) > fwd) {
        double overflow = Math.abs(left) - fwd;
        left -= Math.abs(overflow) * Math.signum(left);
        right -= Math.abs(overflow) * Math.signum(left);
      } else if (Math.abs(right) > fwd) {
        double overflow = Math.abs(right) - fwd;
        left -= Math.abs(overflow) * Math.signum(right);
        right -= Math.abs(overflow) * Math.signum(right);
      }*/

      setVoltage(1, left);
      setVoltage(2, right);
    }
  }

  public void activate() {
    activated = true;
  }

  public void deactivate() {
    activated = false;
  }
}
