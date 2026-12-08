package frc.robot.subsystems.vision;

import static frc.robot.Constants.VisionConstants.*;

import frc.robot.LimelightHelpers;

public class VisionIOLimelight implements VisionIO {
  @Override
  public void updateInputs(VisionIOInputs inputs) {
    inputs.hasTarget = LimelightHelpers.getTV(kLimelightName);
    inputs.rawTxDegrees = LimelightHelpers.getTX(kLimelightName);
    inputs.rawTyDegrees = LimelightHelpers.getTY(kLimelightName);
    inputs.targetArea = LimelightHelpers.getTA(kLimelightName);
    inputs.className = LimelightHelpers.getNeuralClassID(kLimelightName);
  }
}
