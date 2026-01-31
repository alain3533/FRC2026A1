package frc.robot;

import frc.robot.commands.TeleopSwerveCommand;
import frc.robot.subsystems.DriveSubsystem;

import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj2.command.Command;

public class RobotContainer {

  private final DriveSubsystem driveSubsystem = new DriveSubsystem();
  private final XboxController driverController = new XboxController(Constants.OI.DRIVER_CONTROLLER_PORT);

  public RobotContainer() {
    driveSubsystem.setDefaultCommand(
        new TeleopSwerveCommand(driveSubsystem, driverController, true)
    );
  }

  public Command getAutonomousCommand() {
    return null;
  }
}
