// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Claw;
import java.util.function.Supplier;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class ClawArmCommand extends Command {

  public enum ClawArmAction {
    NoAction,
    DropClaw,
    LiftClaw
  }

  private boolean finished = false;

  private final Claw claw;
  private final Supplier<ClawArmAction> input;

  private ClawArmAction current_claw_state;

  /** Creates a new ClawArmCommand. */
  public ClawArmCommand(Claw claw, Supplier<ClawArmAction> input) {
    // Use addRequirements() here to declare subsystem dependencies.
    this.claw = claw;
    this.input = input;
    addRequirements(this.claw);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
    finished = false;
    if (input.get() == ClawArmAction.DropClaw) {
      claw.dropClaw();
      current_claw_state = ClawArmAction.DropClaw;
    } else if (input.get() == ClawArmAction.LiftClaw) {
      claw.liftClaw();
      current_claw_state = ClawArmAction.LiftClaw;
    } else {
      current_claw_state = ClawArmAction.NoAction;
    }
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    // The command cannot be finished if the arm is still moving
    if ((Math.abs(claw.getEncoderVelocity()) > 0.05) && !finished) {

      // If the command is to drop the claw and we are close enough to the dropped position
      if ((current_claw_state == ClawArmAction.DropClaw)
          && (Math.abs(Claw.DROP_POS - claw.getEncoderOutput()) < 0.1)) {
        // The command is finished
        end(false);
      }

      // If the command is to lift the claw and we are close enough to the lifted position
      else if ((current_claw_state == ClawArmAction.DropClaw)
          && (Math.abs(Claw.DROP_POS - claw.getEncoderOutput()) < 0.1)) {
        end(false);
      }
    }
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    finished = true;
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return finished;
  }
}
