package frc.robot.subsystems.hopper;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;

public class HopperIOPhoenix6 implements HopperIO {
  private final TalonFX master;
  private final TalonFX follower;

  private final VoltageOut voltageRequest = new VoltageOut(0);

  private final StatusSignal<Voltage> masterAppliedVolts;
  private final StatusSignal<Voltage> followerAppliedVolts;

  private final StatusSignal<Current> masterSupplyCurrent;
  private final StatusSignal<Current> followerSupplyCurrent;

  private final StatusSignal<Current> masterTorqueCurrent;
  private final StatusSignal<Current> followerTorqueCurrent;

  private final StatusSignal<Temperature> masterTemperature;
  private final StatusSignal<Temperature> followerTemperature;

  private final StatusSignal<AngularVelocity> masterRPS;
  private final StatusSignal<AngularVelocity> followerRPS;

  public HopperIOPhoenix6() {
    master = new TalonFX(2);
    follower = new TalonFX(3);

    var config = new TalonFXConfiguration();
    config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    config.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
    config.Feedback.SensorToMechanismRatio = 1 / 1;
    config.CurrentLimits.SupplyCurrentLimitEnable = true;
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLimit = 30.0;
    config.CurrentLimits.StatorCurrentLimit = 100;

    master.getConfigurator().apply(config);
    follower.getConfigurator().apply(config);

    follower.setControl(new Follower(master.getDeviceID(), MotorAlignmentValue.Opposed));

    masterAppliedVolts = master.getMotorVoltage();
    followerAppliedVolts = follower.getMotorVoltage();

    masterSupplyCurrent = master.getSupplyCurrent();
    followerSupplyCurrent = follower.getSupplyCurrent();

    masterTorqueCurrent = master.getTorqueCurrent();
    followerTorqueCurrent = follower.getTorqueCurrent();

    masterTemperature = master.getDeviceTemp();
    followerTemperature = follower.getDeviceTemp();

    masterRPS = master.getVelocity();
    followerRPS = follower.getVelocity();

    BaseStatusSignal.setUpdateFrequencyForAll(
        50,
        masterAppliedVolts,
        followerAppliedVolts,
        masterSupplyCurrent,
        followerSupplyCurrent,
        masterTorqueCurrent,
        followerTorqueCurrent,
        masterTemperature,
        followerTemperature,
        masterRPS,
        followerRPS);

    master.optimizeBusUtilization();
  }

  private VoltageOut voltageControl(VoltageOut controller, double voltage) {
    return controller.withOutput(MathUtil.clamp(voltage, -12.0, 12.0));
  }

  @Override
  public void setVoltage(double voltage) {
    master.setControl(voltageControl(voltageRequest, voltage));
  }

  @Override
  public void stop() {
    setVoltage(0);
  }

  @Override
  public void setBrakeMode(boolean enabled) {
    master.setNeutralMode(enabled ? NeutralModeValue.Brake : NeutralModeValue.Coast);
    follower.setNeutralMode(enabled ? NeutralModeValue.Brake : NeutralModeValue.Coast);
  }

  @Override
  public void updateInputs(HopperIOInputs inputs) {
    inputs.masterAppliedVolts = masterAppliedVolts.getValueAsDouble();
    inputs.followerAppliedVolts = followerAppliedVolts.getValueAsDouble();

    inputs.masterSupplyCurrent = masterSupplyCurrent.getValueAsDouble();
    inputs.followerSupplyCurrent = followerSupplyCurrent.getValueAsDouble();

    inputs.masterTorqueCurrent = masterTorqueCurrent.getValueAsDouble();
    inputs.followerTorqueCurrent = followerTorqueCurrent.getValueAsDouble();

    inputs.masterTemperature = masterTemperature.getValueAsDouble();
    inputs.followerTemperature = followerTemperature.getValueAsDouble();

    inputs.masterRPS = masterRPS.getValueAsDouble();
    inputs.followerRPS = followerRPS.getValueAsDouble();
  }
}
