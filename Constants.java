package frc.robot;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.util.Units;

public final class Constants {

  public static final class OI {
    public static final int DRIVER_CONTROLLER_PORT = 0;
    public static final double DEADBAND_TRANSLATION = 0.08;
    public static final double DEADBAND_ROTATION = 0.10;
  }

  public static final class Drive {
    // CAN IDs (ajuste si besoin)
    public static final int FL_DRIVE_ID = 1;
    public static final int FR_DRIVE_ID = 2;
    public static final int BL_DRIVE_ID = 3;
    public static final int BR_DRIVE_ID = 4;

    public static final int FL_TURN_ID  = 5;
    public static final int FR_TURN_ID  = 6;
    public static final int BL_TURN_ID  = 7;
    public static final int BR_TURN_ID  = 8;

    // Pigeon2 ID
    public static final int PIGEON_ID = 0;

    // Dimensions chassis (mets tes vraies mesures)
    public static final double TRACK_WIDTH_M = Units.inchesToMeters(22.0);
    public static final double WHEEL_BASE_M  = Units.inchesToMeters(22.0);

    // Points des modules (pour kinematics/odometry)
    public static final Translation2d FL_LOCATION =
        new Translation2d(WHEEL_BASE_M / 2.0,  TRACK_WIDTH_M / 2.0);
    public static final Translation2d FR_LOCATION =
        new Translation2d(WHEEL_BASE_M / 2.0, -TRACK_WIDTH_M / 2.0);
    public static final Translation2d BL_LOCATION =
        new Translation2d(-WHEEL_BASE_M / 2.0,  TRACK_WIDTH_M / 2.0);
    public static final Translation2d BR_LOCATION =
        new Translation2d(-WHEEL_BASE_M / 2.0, -TRACK_WIDTH_M / 2.0);

    // Limites téléop
    public static final double MAX_VEL_MPS = 3.0;         // ajuste
    public static final double MAX_ANG_VEL_RADPS = 4.0;   // ajuste

    // --- Drive conversion (NEO Vortex internal encoder) ---
    // À AJUSTER selon ton module : wheel diam + gear ratio
    public static final double WHEEL_DIAMETER_M = Units.inchesToMeters(4.0);
    public static final double DRIVE_GEAR_RATIO = 6.75; // EXEMPLE: moteur -> roue
    // NEO = 1 rotation "position" = 1 tour moteur
    public static final double DRIVE_POS_FACTOR_M =
        (Math.PI * WHEEL_DIAMETER_M) / DRIVE_GEAR_RATIO; // m par tour moteur
    public static final double DRIVE_VEL_FACTOR_MPS =
        DRIVE_POS_FACTOR_M / 60.0; // (RPM -> m/s)

    // --- Turn absolute encoder (Through-Bore) ---
    // Offsets (RADIANS). Mets tes offsets mesurés (ex: degrés -> radians)
    // Convention: angle module "0" = roue pointant vers l'avant robot.
    public static final double FL_OFFSET_RAD = Units.degreesToRadians(62.1);
public static final double FR_OFFSET_RAD = Units.degreesToRadians(62.1);
public static final double BL_OFFSET_RAD = Units.degreesToRadians(401.7); // équivaut à 41.7°
public static final double BR_OFFSET_RAD = Units.degreesToRadians(161.2);

    // Inversions (ajuste selon ton montage)
    public static final boolean FL_DRIVE_INVERTED = false;
    public static final boolean FR_DRIVE_INVERTED = true;
    public static final boolean BL_DRIVE_INVERTED = false;
    public static final boolean BR_DRIVE_INVERTED = true;

    public static final boolean FL_TURN_INVERTED = false;
    public static final boolean FR_TURN_INVERTED = false;
    public static final boolean BL_TURN_INVERTED = false;
    public static final boolean BR_TURN_INVERTED = false;

    // PID pivot (start safe)
    public static final double TURN_kP = 3.5;
    public static final double TURN_kI = 0.0;
    public static final double TURN_kD = 0.1;

    // PID drive (optionnel au début; tu peux rester open-loop si tu veux)
    public static final double DRIVE_kP = 0.2;
    public static final double DRIVE_kI = 0.0;
    public static final double DRIVE_kD = 0.0;
    public static final double DRIVE_kFF = 0.0; // tu peux laisser 0 au début

    // Seuil "on ne bouge pas le pivot"
    public static final double HOLD_SPEED_MPS = 0.05;
  }

  private Constants() {}
}
