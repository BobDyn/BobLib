"""Closed bus circuits retain a solution at motoring and regenerative voltage limits."""
import pytest
from test_brake_placement import run_model


@pytest.mark.parametrize('voltage,power', [(588, -5000), (200.1, 5000), (600, -5000), (180, 5000)])
def test_resistive_bus_voltage_limit(tmp_path, voltage, power):
    model = tmp_path/'VoltageLimit.mo'
    model.write_text(f'''model VoltageLimit
  BobLib.PowerElectronics.Internal.InverterDCCore inverter(
    pInverter(V_dc_min=200, V_dc_max=588));
  Modelica.Electrical.Analog.Sources.ConstantVoltage source(V={voltage});
  Modelica.Electrical.Analog.Basic.Resistor resistance(R=0.13);
  Modelica.Electrical.Analog.Basic.Ground ground;
equation
  connect(source.p,resistance.p);
  connect(resistance.n,inverter.p);
  connect(source.n,ground.p);
  connect(inverter.n,ground.p);
  inverter.P_req={power};
  assert(abs(inverter.V_dc-({voltage}-0.13*inverter.I_dc))<1e-7,
    "Bus voltage and source resistance disagree");
  assert(inverter.P_loss>=0, "Inverter generated electrical energy");
  assert(abs(inverter.P_out)<abs({power}), "Voltage limit did not reduce conversion power");
  assert({str(voltage != 588).lower()} or inverter.V_dc<=588,
    "Regeneration exceeded the upper voltage limit");
  assert({str(voltage != 200.1).lower()} or inverter.V_dc>=200,
    "Motoring exceeded the lower voltage limit");
end VoltageLimit;
''')
    run_model(tmp_path, f'loadFile("{model}"); simulate(VoltageLimit,stopTime=0.02,tolerance=1e-9);')
