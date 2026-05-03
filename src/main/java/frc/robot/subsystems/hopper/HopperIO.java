package frc.robot.subsystems.hopper;

import org.littletonrobotics.junction.AutoLog;

public interface HopperIO {
  @AutoLog
  public static class HopperIOInputs {
    public double masterAppliedVolts = 0.0;
    public double followerAppliedVolts = 0.0;

    public double masterSupplyCurrent = 0.0;
    public double followerSupplyCurrent = 0.0;

    public double masterTorqueCurrent = 0.0;
    public double followerTorqueCurrent = 0.0;

    public double masterTemperature = 0.0;
    public double followerTemperature = 0.0;

    public double masterRPS = 0.0;
    public double followerRPS = 0.0;
  }

  default void setVoltage(double voltage) {}

  default void updateInputs(HopperIOInputs inputs) {}

  default void setBrakeMode(boolean enable) {}

  default void stop() {}
}
