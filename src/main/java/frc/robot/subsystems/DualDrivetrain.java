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
      setVoltage(1, fwd + rot);
      setVoltage(2, fwd - rot);
    }
  }

  public void activate() {
    activated = true;
  }

  public void deactivate() {
    activated = false;
  }
}
