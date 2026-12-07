// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Claw;
import java.util.function.Supplier;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class ClawArmCommand extends Command {

  private boolean finished = false;

  private final Claw claw;
  private final Supplier<Claw.ClawArmPosition> input;

  private Claw.ClawArmPosition current_claw_state;

  /** Creates a new ClawArmCommand. */
  public ClawArmCommand(Claw claw, Supplier<Claw.ClawArmPosition> input) {
    // Use addRequirements() here to declare subsystem dependencies.
    this.claw = claw;
    this.input = input;
    addRequirements(this.claw);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
    System.out.println("ClawArmCommand started");
    finished = false;
    if (input.get() == Claw.ClawArmPosition.Dropped) {
      claw.dropClaw();
      current_claw_state = Claw.ClawArmPosition.Dropped;
    } else if (input.get() == Claw.ClawArmPosition.Lifted) {
      claw.liftClaw();
      current_claw_state = Claw.ClawArmPosition.Lifted;
    }
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    // The command cannot be finished if the arm is still moving
    if ((Math.abs(claw.getEncoderVelocity()) > 0.05) && !finished) {
      if (claw.isInState(current_claw_state)) {
        finished = true;
      }
    }
    System.out.println("ClawArmCommand running");
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    System.out.println("ClawArmCommand finished");
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return finished;
  }
}
