// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj.PneumaticsModuleType;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandGenericHID;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.commands.DualDrivetrainCommand;
import frc.robot.subsystems.Claw;
import frc.robot.subsystems.DualDrivetrain;
import frc.robot.subsystems.TalonSRXDualDrivetrain;
import java.util.Set;
import java.util.function.Function;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */
public class RobotContainer {

  private final DualDrivetrain dt;
  private final Claw claw;
  private final CommandGenericHID hid;

  private static final double DT_VOLTAGE = 3.0;
  private static final double TRIGGER_RAMP = 1.5;

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    // Configure the trigger bindings
    claw = new Claw(60, PneumaticsModuleType.CTREPCM, 0, 1);
    dt = new TalonSRXDualDrivetrain(2, 4, 3, 5);
    hid = new CommandGenericHID(0);
    configureBindings();
  }

  /**
   * Use this method to define your trigger->command mappings. Triggers can be created via the
   * {@link Trigger#Trigger(java.util.function.BooleanSupplier)} constructor with an arbitrary
   * predicate, or via the named factories in {@link
   * edu.wpi.first.wpilibj2.command.button.CommandGenericHID}'s subclasses for {@link
   * CommandXboxController Xbox}/{@link edu.wpi.first.wpilibj2.command.button.CommandPS4Controller
   * PS4} controllers or {@link edu.wpi.first.wpilibj2.command.button.CommandJoystick Flight
   * joysticks}.
   */
  private void configureBindings() {
    Trigger button_a = hid.button(1); // Drop the claw, close grabber to grab object
    Trigger button_y = hid.button(4); // Lift the claw, open grabber to drop object in bin

    button_a.onTrue(
        Commands.defer(
            () ->
                claw.makeCommand(
                    Claw.ClawArmPosition.Dropped, true), // Use the command factory to bind
            Set.of(claw)));

    button_y.onTrue(
        Commands.defer(() -> claw.makeCommand(Claw.ClawArmPosition.Lifted, false), Set.of(claw)));
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  /*
  public Command getAutonomousCommand() {
    // An example command will be run in autonomous
    return Command
  } */

  public Command getTeleopCommand() {

    Function<Double, Double> trigger_smooth =
        trigger -> Math.pow(Math.pow(2, TRIGGER_RAMP - 1.0) * trigger, 1.0 / TRIGGER_RAMP);

    return new DualDrivetrainCommand(
        dt,
        () -> DT_VOLTAGE * -hid.getRawAxis(1), // Use joystick
        () ->
            DT_VOLTAGE
                * /*trigger_smooth.apply */ (hid.getRawAxis(3) - hid.getRawAxis(2)) // Use triggers
        );
  }

  public void activate() {
    dt.activate();
    claw.activate();
  }

  public void deactivate() {
    dt.deactivate();
    claw.deactivate();
  }
}
