package frc.robot;

import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.RobotBase;

public final class Constants {
  public static final Mode simMode = Mode.SIM;
  public static final Mode currentMode = RobotBase.isReal() ? Mode.REAL : simMode;

  public static enum Mode {
    REAL,
    SIM,
    REPLAY
  }

  public static final class IntakeConstants {
    public static final int kIntakeCanId = 10; // Next available CAN ID after 1-8 (swerve) & 9 (Pigeon 2.0)
    public static final int kBeamBreakDioPort = 0; // roboRIO DIO port for infrared note beam-break sensor
    public static final int kCurrentLimit = 40;
    public static final double kIntakePercent = 0.85;
  }

  public static final class VisionConstants {
    public static final String kLimelightName = "limelight";
    public static final double kCameraZHeightMeters = Units.inchesToMeters(22.027);
    public static final double kCameraPitchDegrees = 45.0;
    public static final double kCameraRollDegrees = 180.0;
    public static final double kNoteCenterHeightMeters = Units.inchesToMeters(1.0);
  }
}
