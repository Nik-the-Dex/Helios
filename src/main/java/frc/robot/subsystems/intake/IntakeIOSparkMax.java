package frc.robot.subsystems.intake;

import static frc.robot.Constants.IntakeConstants.*;
import static frc.robot.Util.SparkUtil.*;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.wpilibj.DigitalInput;
import java.util.function.DoubleSupplier;

public class IntakeIOSparkMax implements IntakeIO {
  private final SparkMax intakeSpark = new SparkMax(kIntakeCanId, MotorType.kBrushless);
  private final RelativeEncoder encoder = intakeSpark.getEncoder();
  private final DigitalInput irBeamBreak = new DigitalInput(kBeamBreakDioPort);
  private final Debouncer connectedDebounce = new Debouncer(0.5);

  @SuppressWarnings("removal")
  public IntakeIOSparkMax() {
    var config = new SparkMaxConfig();
    config
        .idleMode(IdleMode.kBrake)
        .smartCurrentLimit(kCurrentLimit)
        .voltageCompensation(12.0);
    tryUntilOk(
        intakeSpark,
        5,
        () ->
            intakeSpark.configure(
                config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters));
  }

  @Override
  public void updateInputs(IntakeIOInputs inputs) {
    sparkStickyFault = false;
    ifOk(
        intakeSpark,
        new DoubleSupplier[] {intakeSpark::getAppliedOutput, intakeSpark::getBusVoltage},
        (values) -> inputs.appliedVolts = values[0] * values[1]);
    ifOk(intakeSpark, intakeSpark::getOutputCurrent, (value) -> inputs.currentAmps = value);
    ifOk(intakeSpark, encoder::getVelocity, (value) -> inputs.velocityRPM = value);
    inputs.connected = connectedDebounce.calculate(!sparkStickyFault);

    // Standard IR break-beam sensors pull the roboRIO DIO line LOW (false) when the beam is broken
    inputs.hasNote = !irBeamBreak.get();
  }

  @Override
  public void setPercentOutput(double percent) {
    intakeSpark.set(percent);
  }
}
