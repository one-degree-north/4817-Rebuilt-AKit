package frc.robot.subsystems.roller;

import org.littletonrobotics.junction.AutoLog;

public interface RollerIO {

  @AutoLog
  public static class RollerIOInputs {
    public double motorVoltage = 0.0;
    public double motorSupplyCurrent = 0.0;
    public double motorTorqueCurrent = 0.0;
    public double motorTemperature = 0.0;
    public double motorRPS = 0.0;
  }

  default void setVoltage(double voltage) {}

  default void updateInputs(RollerIOInputs inputs) {}

  default void stop() {}
}
