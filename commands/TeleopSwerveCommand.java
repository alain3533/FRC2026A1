package frc.robot.commands;

import frc.robot.Constants;
import frc.robot.subsystems.DriveSubsystem;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj2.command.Command;

public class TeleopSwerveCommand extends Command {

  private final DriveSubsystem drive;
  private final XboxController controller;
  private final boolean fieldRelative;

  public TeleopSwerveCommand(DriveSubsystem drive, XboxController controller, boolean fieldRelative) {
    this.drive = drive;
    this.controller = controller;
    this.fieldRelative = fieldRelative;
    addRequirements(drive);
  }

  @Override
  public void execute() {
    double x = -controller.getLeftY();
    double y = -controller.getLeftX();
    double r = -controller.getRightX();

    x = MathUtil.applyDeadband(x, Constants.OI.DEADBAND_TRANSLATION);
    y = MathUtil.applyDeadband(y, Constants.OI.DEADBAND_TRANSLATION);
    r = MathUtil.applyDeadband(r, Constants.OI.DEADBAND_ROTATION);

    // si neutre -> stop net
    if (Math.abs(x) < 1e-3 && Math.abs(y) < 1e-3 && Math.abs(r) < 1e-3) {
      drive.stop();
      return;
    }

    double xSpeed = x * Constants.Drive.MAX_VEL_MPS;
    double ySpeed = y * Constants.Drive.MAX_VEL_MPS;
    double rot    = r * Constants.Drive.MAX_ANG_VEL_RADPS;

    drive.drive(xSpeed, ySpeed, rot, fieldRelative);
  }

  @Override
  public void end(boolean interrupted) {
    drive.stop();
  }
}
