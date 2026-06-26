model DabClosedLoop
  // Parameters
  parameter Real Vp_val   = 400;
  parameter Real Vs_val   = 400;
  parameter Real fsw      = 100e3;
  parameter Real L_val    = 30e-6;
  parameter Real n_val    = 1;
  parameter Real Pref_val = 3000  "commanded power, W (+ve = P -> S)";

  // DC sources
  Modelica.Electrical.Analog.Sources.ConstantVoltage Vp(V=Vp_val);
  Modelica.Electrical.Analog.Sources.ConstantVoltage Vs(V=Vs_val);
  Modelica.Electrical.Analog.Basic.Ground gnd_p;
  Modelica.Electrical.Analog.Basic.Ground gnd_s;

  // Primary full-bridge
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SpAt;
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SpAb;
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SpBt;
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SpBb;

  // Link
  Modelica.Electrical.Analog.Basic.Inductor L(L=L_val, i(start=0, fixed=true));
  Modelica.Electrical.Analog.Ideal.IdealTransformer T1(n=n_val);

  // Secondary full-bridge
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SsCt;
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SsCb;
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SsDt;
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SsDb;

  // Power measurement + averaging
  Modelica.Electrical.Analog.Sensors.PowerSensor pSec;
  Modelica.Blocks.Sources.RealExpression pRaw(y=pSec.power);
  Modelica.Blocks.Continuous.FirstOrder pAvg(T=50e-6, y_start=0);

  // Control: PI on power
  Modelica.Blocks.Sources.Constant Pref(k=Pref_val);
  Modelica.Blocks.Continuous.LimPID pi(
    controllerType=Modelica.Blocks.Types.SimpleController.PI,
    k=2e-5,
    Ti=1e-3,
    yMax=0.25,
    yMin=-0.25,
    y_start=0);
    
  Modelica.Blocks.Continuous.FirstOrder dCmd(T=50e-6, y_start=0);

  // VCO: master phase accumulator
  Modelica.Blocks.Sources.Constant one(k=1);
  Modelica.Blocks.Continuous.Integrator phaseAcc(k=fsw, y_start=0);

  // Gate generation: 2 signals per bridge
  Modelica.Blocks.Sources.BooleanExpression gA(y=mod(phaseAcc.y, 1.0) < 0.5);
  Modelica.Blocks.Sources.BooleanExpression gC(y=mod(phaseAcc.y - dCmd.y, 1.0) < 0.5);
  Modelica.Blocks.Logical.Not gB;
  Modelica.Blocks.Logical.Not gD;

equation
  // Primary bridge
  connect(Vp.p, SpAt.p);
  connect(SpAt.n, SpAb.p);     // node nA
  connect(SpAb.n, Vp.n);
  connect(Vp.p, SpBt.p);
  connect(SpBt.n, SpBb.p);     // node nB
  connect(SpBb.n, Vp.n);
  connect(Vp.n, gnd_p.p);

  // Link
  connect(SpAt.n, L.p);        // nA -> L
  connect(L.n, T1.p1);
  connect(T1.n1, SpBt.n);      // -> nB

  // Secondary bridge (with PowerSensor in series with Vs.n, sign-corrected from 5a)
  connect(Vs.p, SsCt.p);
  connect(SsCt.n, SsCb.p);     // node nC
  connect(SsCb.n, pSec.nc);
  connect(pSec.pc, Vs.n);
  connect(Vs.p, SsDt.p);
  connect(SsDt.n, SsDb.p);     // node nD
  connect(SsDb.n, pSec.nc);
  connect(Vs.n, gnd_s.p);

  // Transformer secondary
  connect(T1.p2, SsCt.n);      // -> nC
  connect(T1.n2, SsDt.n);      // -> nD

  // PowerSensor voltage taps
  connect(pSec.pv, Vs.p);
  connect(pSec.nv, Vs.n);

  // Filtering + PI loop
  connect(pRaw.y, pAvg.u);
  connect(Pref.y, pi.u_s);
  connect(pAvg.y, pi.u_m);

  // VCO
  connect(one.y, phaseAcc.u);

  // Gate distribution: each bridge has 2 unique gates (top/bottom pairs cross diagonally)
  connect(gA.y, gB.u);
  connect(gC.y, gD.u);
  
  connect(pi.y, dCmd.u);

  connect(gA.y, SpAt.control);
  connect(gA.y, SpBb.control);
  connect(gB.y, SpAb.control);
  connect(gB.y, SpBt.control);

  connect(gC.y, SsCt.control);
  connect(gC.y, SsDb.control);
  connect(gD.y, SsCb.control);
  connect(gD.y, SsDt.control);
end DabClosedLoop;