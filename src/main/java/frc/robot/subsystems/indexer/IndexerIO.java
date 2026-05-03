package frc.robot.subsystems.indexer;

import org.littletonrobotics.junction.AutoLog;

public interface IndexerIO {

  @AutoLog
  public static class IndexerIOInputs {
    public double motorVoltage = 0.0;
    public double motorSupplyCurrent = 0.0;
    public double motorTorqueCurrent = 0.0;
    public double motorTemperature = 0.0;
    public double motorRPS = 0.0;
  }

  default void setVoltage(double voltage) {}

  default void updateInputs(IndexerIOInputs inputs) {}

  default void stop() {}
}
