// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.robot.subsystems.Claw;
import java.util.function.Supplier;

// NOTE:  Consider using this command inline, rather than writing a subclass.  For more
// information, see:
// https://docs.wpilib.org/en/stable/docs/software/commandbased/convenience-features.html
public class ClawGrabberCommand extends InstantCommand {

  private final Claw claw;
  private final Supplier<Boolean> is_closed;

  public ClawGrabberCommand(Claw claw, Supplier<Boolean> is_closed) {
    // Use addRequirements() here to declare subsystem dependencies.
    this.claw = claw;
    this.is_closed = is_closed;
    addRequirements(this.claw);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
    System.out.println("ClawGrabberCommand ran");
    if (is_closed.get()) {
      claw.closeClaw();
    } else {
      claw.openClaw();
    }
  }
}
