package frc.robot.subsystems;

import frc.robot.Constants;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkAbsoluteEncoder;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;

public class SwerveModule {

  private final SparkFlex driveMotor;   // NEO Vortex + SparkFlex
  private final SparkMax  turnMotor;    // NEO 550 + SparkMax

  private final RelativeEncoder driveEncoder;         // encoder relatif interne (moteur)
  private final SparkAbsoluteEncoder turnAbsEncoder;  // absolute duty-cycle via data port

  private final PIDController turnPID;
  private final double angleOffsetRad;

  public SwerveModule(
      int driveId,
      int turnId,
      boolean driveInverted,
      boolean turnInverted,
      double angleOffsetRad
  ) {
    this.angleOffsetRad = angleOffsetRad;

    driveMotor = new SparkFlex(driveId, MotorType.kBrushless);
    turnMotor  = new SparkMax(turnId, MotorType.kBrushless);

    driveMotor.setInverted(driveInverted);
    turnMotor.setInverted(turnInverted);

    // ✅ REVLib Spark API: getEncoder() existe sur SparkBase
    driveEncoder = driveMotor.getEncoder();

    // ✅ Data port absolute encoder: getAbsoluteEncoder() (sans Type)
    turnAbsEncoder = turnMotor.getAbsoluteEncoder();

    // PID pivot WPILib (continuous)
    turnPID = new PIDController(Constants.Drive.TURN_kP, Constants.Drive.TURN_kI, Constants.Drive.TURN_kD);
    turnPID.enableContinuousInput(-Math.PI, Math.PI);
  }

  // ---------------------------
  // Conversions manuelles (robuste)
  // ---------------------------

  private double motorRotToMeters(double motorRot) {
    return motorRot * Constants.Drive.DRIVE_POS_FACTOR_M;
  }

  private double motorRPMToMps(double rpm) {
    return rpm * Constants.Drive.DRIVE_VEL_FACTOR_MPS;
  }

  // ---------------------------
  // Mesures
  // ---------------------------

  /** Angle module corrigé offset, dans [-pi..pi]. */
  public Rotation2d getTurnAngle() {
    // SparkAbsoluteEncoder: typiquement en rotations [0..1)
    double rotations = turnAbsEncoder.getPosition();
    double rad = rotations * 2.0 * Math.PI;

    rad -= angleOffsetRad;
    rad = MathUtil.angleModulus(rad);

    return new Rotation2d(rad);
  }

  public SwerveModuleState getState() {
    return new SwerveModuleState(
        motorRPMToMps(driveEncoder.getVelocity()),
        getTurnAngle()
    );
  }

  public SwerveModulePosition getPosition() {
    return new SwerveModulePosition(
        motorRotToMeters(driveEncoder.getPosition()),
        getTurnAngle()
    );
  }

  // ---------------------------
  // Commande
  // ---------------------------

  public void stop() {
    driveMotor.stopMotor();
    turnMotor.stopMotor();
  }

  public void setDesiredState(SwerveModuleState desired) {

    // évite de chasser l’angle si on ne roule pas
    if (Math.abs(desired.speedMetersPerSecond) < Constants.Drive.HOLD_SPEED_MPS) {
      driveMotor.set(0.0);
      turnMotor.set(0.0);
      return;
    }

    Rotation2d currentAngle = getTurnAngle();
    SwerveModuleState state = SwerveModuleState.optimize(desired, currentAngle);

    // Drive open-loop (safe)
    double driveCmd = state.speedMetersPerSecond / Constants.Drive.MAX_VEL_MPS;
    driveCmd = MathUtil.clamp(driveCmd, -0.6, 0.6);
    driveMotor.set(driveCmd);

    // Pivot PID
    double turnCmd = turnPID.calculate(currentAngle.getRadians(), state.angle.getRadians());
    turnCmd = MathUtil.clamp(turnCmd, -0.6, 0.6);
    turnMotor.set(turnCmd);
  }
}
