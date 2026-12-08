package frc.robot.subsystems.vision;

import static frc.robot.Constants.VisionConstants.*;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

public class Vision extends SubsystemBase {
  private final VisionIO io;
  private final VisionIOInputsAutoLogged inputs = new VisionIOInputsAutoLogged();

  public Vision(VisionIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Vision", inputs);
  }

  public boolean hasNoteTarget() {
    return inputs.hasTarget;
  }

  @AutoLogOutput(key = "Vision/CorrectedTxDegrees")
  public double getCorrectedTxDegrees() {
    double rollRad = Math.toRadians(kCameraRollDegrees);
    return inputs.rawTxDegrees * Math.cos(rollRad) - inputs.rawTyDegrees * Math.sin(rollRad);
  }

  @AutoLogOutput(key = "Vision/CorrectedTyDegrees")
  public double getCorrectedTyDegrees() {
    double rollRad = Math.toRadians(kCameraRollDegrees);
    return inputs.rawTxDegrees * Math.sin(rollRad) + inputs.rawTyDegrees * Math.cos(rollRad);
  }

  @AutoLogOutput(key = "Vision/NoteDistanceMeters")
  public double getNoteDistanceMeters() {
    if (!inputs.hasTarget) {
      return 0.0;
    }
    double downwardAngleRad = Math.toRadians(kCameraPitchDegrees - getCorrectedTyDegrees());
    if (Math.abs(Math.tan(downwardAngleRad)) < 1e-4) {
      return 0.0;
    }
    return (kCameraZHeightMeters - kNoteCenterHeightMeters) / Math.tan(downwardAngleRad);
  }
}
