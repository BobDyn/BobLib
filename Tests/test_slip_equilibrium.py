"""Algebraic tire slip is the constant-input equilibrium of transient slip."""
from test_brake_placement import run_model


def test_slip_models_share_forward_reverse_and_low_speed_equilibrium(tmp_path):
    model = tmp_path / 'SlipEquilibrium.mo'
    model.write_text('''model SlipEquilibrium
  parameter Real vx[9]={10,10,-10,-10,0,0,0.01,-0.01,10} "Signed road speeds in m/s";
  parameter Real vy[9]={1,-1,1,-1,0,1,0.1,-0.1,20} "Lateral road speeds in m/s";
  parameter Real omega[9]={48,32,-48,-32,0,100,0.1,-0.1,1000} "Wheel speeds in rad/s";
  BobLib.Chassis.Suspension.Tires.MF52.SlipModel.KinematicSlip kinematic[9];
  BobLib.Chassis.Suspension.Tires.MF52.SlipModel.TransientSlip transient[9];
equation
  for i in 1:9 loop
    kinematic[i].Vx=vx[i]; transient[i].Vx=vx[i];
    kinematic[i].Vy=vy[i]; transient[i].Vy=vy[i];
    kinematic[i].omega=omega[i]; transient[i].omega=omega[i];
    kinematic[i].R0=0.25; transient[i].R0=0.25;
    kinematic[i].Fz=721; transient[i].Fz=721;
    kinematic[i].gamma=0; transient[i].gamma=0;
    assert(abs(kinematic[i].kappa-transient[i].kappa)<1e-8, "Longitudinal steady slip differs between models");
    assert(abs(kinematic[i].alpha-transient[i].alpha)<1e-8, "Lateral steady slip differs between models");
    assert(abs(der(transient[i].u))<1e-8 and abs(der(transient[i].v))<1e-8, "Transient slip must start at constant-input equilibrium");
  end for;
  assert(abs(kinematic[1].kappa-2/sqrt(100.25))<1e-8, "Road-speed slip normalization");
  assert(abs(kinematic[1].alpha-atan(-1/sqrt(100.25)))<1e-8, "Geometric slip angle");
end SlipEquilibrium;
''')
    run_model(tmp_path, f'loadFile("{model}"); simulate(SlipEquilibrium, stopTime=0.01, tolerance=1e-8);')
