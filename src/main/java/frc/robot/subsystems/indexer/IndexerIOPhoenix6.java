package frc.robot.subsystems.indexer;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;

public class IndexerIOPhoenix6 implements IndexerIO {
  private final TalonFX motor;

  private final VoltageOut voltageRequest = new VoltageOut(0);

  private final StatusSignal<Voltage> motorVoltage;
  private final StatusSignal<Current> motorSupplyCurrent;
  private final StatusSignal<Current> motorTorqueCurrent;
  private final StatusSignal<Temperature> motorTemperature;
  private final StatusSignal<AngularVelocity> motorRPS;

  public IndexerIOPhoenix6() {
    motor = new TalonFX(6);

    var config = new TalonFXConfiguration();
    config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    config.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
    config.Feedback.SensorToMechanismRatio = 1 / 1;
    config.CurrentLimits.SupplyCurrentLimitEnable = true;
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLimit = 30.0;
    config.CurrentLimits.StatorCurrentLimit = 100;

    motor.getConfigurator().apply(config);

    this.motorVoltage = motor.getMotorVoltage();
    this.motorSupplyCurrent = motor.getSupplyCurrent();
    this.motorTorqueCurrent = motor.getTorqueCurrent();
    this.motorTemperature = motor.getDeviceTemp();
    this.motorRPS = motor.getRotorVelocity();

    BaseStatusSignal.setUpdateFrequencyForAll(
        50, motorVoltage, motorSupplyCurrent, motorTorqueCurrent, motorTemperature, motorRPS);

    motor.optimizeBusUtilization();
  }

  private VoltageOut voltageControl(VoltageOut controller, double voltage) {
    return controller.withOutput(MathUtil.clamp(voltage, -12.0, 12.0));
  }

  @Override
  public void setVoltage(double voltage) {
    motor.setControl(voltageControl(voltageRequest, voltage));
  }

  @Override
  public void stop() {
    setVoltage(0);
  }

  @Override
  public void updateInputs(IndexerIOInputs inputs) {
    inputs.motorVoltage = motorVoltage.getValueAsDouble();
    inputs.motorSupplyCurrent = motorSupplyCurrent.getValueAsDouble();
    inputs.motorTorqueCurrent = motorTorqueCurrent.getValueAsDouble();
    inputs.motorTemperature = motorTemperature.getValueAsDouble();
    inputs.motorRPS = motorRPS.getValueAsDouble();
  }
}
