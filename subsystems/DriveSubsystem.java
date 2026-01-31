package frc.robot.subsystems;

import frc.robot.Constants;

import com.ctre.phoenix6.hardware.Pigeon2;

import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.*;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class DriveSubsystem extends SubsystemBase {

  private final Pigeon2 gyro = new Pigeon2(Constants.Drive.PIGEON_ID);

  private final SwerveModule frontLeft = new SwerveModule(
      Constants.Drive.FL_DRIVE_ID, Constants.Drive.FL_TURN_ID,
      Constants.Drive.FL_DRIVE_INVERTED, Constants.Drive.FL_TURN_INVERTED,
      Constants.Drive.FL_OFFSET_RAD
  );

  private final SwerveModule frontRight = new SwerveModule(
      Constants.Drive.FR_DRIVE_ID, Constants.Drive.FR_TURN_ID,
      Constants.Drive.FR_DRIVE_INVERTED, Constants.Drive.FR_TURN_INVERTED,
      Constants.Drive.FR_OFFSET_RAD
  );

  private final SwerveModule backLeft = new SwerveModule(
      Constants.Drive.BL_DRIVE_ID, Constants.Drive.BL_TURN_ID,
      Constants.Drive.BL_DRIVE_INVERTED, Constants.Drive.BL_TURN_INVERTED,
      Constants.Drive.BL_OFFSET_RAD
  );

  private final SwerveModule backRight = new SwerveModule(
      Constants.Drive.BR_DRIVE_ID, Constants.Drive.BR_TURN_ID,
      Constants.Drive.BR_DRIVE_INVERTED, Constants.Drive.BR_TURN_INVERTED,
      Constants.Drive.BR_OFFSET_RAD
  );

  private final SwerveDriveKinematics kinematics = new SwerveDriveKinematics(
      Constants.Drive.FL_LOCATION,
      Constants.Drive.FR_LOCATION,
      Constants.Drive.BL_LOCATION,
      Constants.Drive.BR_LOCATION
  );

  private final SwerveDrivePoseEstimator poseEstimator;

  public DriveSubsystem() {
    gyro.reset();

    poseEstimator = new SwerveDrivePoseEstimator(
        kinematics,
        getHeading(),
        getModulePositions(),
        new Pose2d()
    );
  }

  public Rotation2d getHeading() {
    return Rotation2d.fromDegrees(gyro.getYaw().getValueAsDouble());
  }

  public void zeroHeading() {
    gyro.reset();
  }

  public Pose2d getPose() {
    return poseEstimator.getEstimatedPosition();
  }

  public void resetPose(Pose2d pose) {
    poseEstimator.resetPosition(getHeading(), getModulePositions(), pose);
  }

  private SwerveModulePosition[] getModulePositions() {
    return new SwerveModulePosition[] {
        frontLeft.getPosition(),
        frontRight.getPosition(),
        backLeft.getPosition(),
        backRight.getPosition()
    };
  }

  @Override
  public void periodic() {
    poseEstimator.update(getHeading(), getModulePositions());
  }

  public void drive(double xSpeedMps, double ySpeedMps, double rotRadPerSec, boolean fieldRelative) {

    // stop si commande quasi nulle
    double mag = Math.hypot(xSpeedMps, ySpeedMps);
    if (mag < 0.02 && Math.abs(rotRadPerSec) < 0.02) {
      stop();
      return;
    }

    ChassisSpeeds speeds = fieldRelative
        ? ChassisSpeeds.fromFieldRelativeSpeeds(xSpeedMps, ySpeedMps, rotRadPerSec, getHeading())
        : new ChassisSpeeds(xSpeedMps, ySpeedMps, rotRadPerSec);

    SwerveModuleState[] states = kinematics.toSwerveModuleStates(speeds);
    SwerveDriveKinematics.desaturateWheelSpeeds(states, Constants.Drive.MAX_VEL_MPS);

    frontLeft.setDesiredState(states[0]);
    frontRight.setDesiredState(states[1]);
    backLeft.setDesiredState(states[2]);
    backRight.setDesiredState(states[3]);
  }

  public void stop() {
    frontLeft.stop();
    frontRight.stop();
    backLeft.stop();
    backRight.stop();
  }
}
