package frc.robot.subsystems.vision;

import org.littletonrobotics.junction.AutoLog;

public interface VisionIO {
  @AutoLog
  public static class VisionIOInputs {
    public boolean hasTarget = false;
    public double rawTxDegrees = 0.0;
    public double rawTyDegrees = 0.0;
    public double targetArea = 0.0;
    public String className = "";
  }

  public default void updateInputs(VisionIOInputs inputs) {}
}
