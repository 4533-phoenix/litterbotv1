// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.robot.subsystems.DualDrivetrain;
import java.util.function.Supplier;

// NOTE:  Consider using this command inline, rather than writing a subclass.  For more
// information, see:
// https://docs.wpilib.org/en/stable/docs/software/commandbased/convenience-features.html
public class DualDrivetrainCommand extends InstantCommand {
  private DualDrivetrain dt;
  private Supplier<Double> fwd;
  private Supplier<Double> rot;

  public DualDrivetrainCommand(DualDrivetrain dt, Supplier<Double> fwd, Supplier<Double> rot) {
    this.dt = dt;
    this.fwd = fwd;
    this.rot = rot;
    addRequirements(this.dt);
  }

  @Override
  public void initialize() {}

  @Override
  public void execute() {
    dt.setDriveTrain(fwd.get(), rot.get());
  }

  @Override
  public boolean isFinished() {
    return false;
  }
}
