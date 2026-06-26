model DabOpenLoop
  // Parameters
  parameter Real Vp_val    = 400      "primary DC (backplane, V)";
  parameter Real Vs_val    = 400      "secondary DC (peer, V)";
  parameter Real fsw       = 100e3    "switching freq (Hz)";
  parameter Real T_sw      = 1/fsw;
  parameter Real phi_deg   = -30       "phase shift, deg (+ve = P -> S)";
  parameter Real phi_t     = (phi_deg/360) * T_sw "phase shift in seconds";
  parameter Real L_val     = 30e-6    "series link inductor (H)";
  parameter Real n_val     = 1        "transformer turns ratio";

  // DC sources
  Modelica.Electrical.Analog.Sources.ConstantVoltage Vp(V=Vp_val);
  Modelica.Electrical.Analog.Sources.ConstantVoltage Vs(V=Vs_val);
  Modelica.Electrical.Analog.Basic.Ground gnd_p;
  Modelica.Electrical.Analog.Basic.Ground gnd_s;

  // Primary full-bridge (legs A and B)
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SpAt;
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SpAb;
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SpBt;
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SpBb;

  // Link: series inductor + ideal transformer
  Modelica.Electrical.Analog.Basic.Inductor L(L=L_val, i(start=0, fixed=true));
  Modelica.Electrical.Analog.Ideal.IdealTransformer T1(n=n_val);

  // Secondary full-bridge (legs C and D)
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SsCt;
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SsCb;
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SsDt;
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SsDb;

  // Power sensor (in series with Vs.n return path)
  Modelica.Electrical.Analog.Sensors.PowerSensor pSec;

  // Gates: 4 BooleanPulse, complementary bottoms via Not
  Modelica.Blocks.Sources.BooleanPulse gpA(period=T_sw, width=50, startTime=0);
  Modelica.Blocks.Sources.BooleanPulse gpB(period=T_sw, width=50, startTime=T_sw/2);
  Modelica.Blocks.Sources.BooleanPulse gsC(period=T_sw, width=50, startTime=phi_t);
  Modelica.Blocks.Sources.BooleanPulse gsD(period=T_sw, width=50, startTime=phi_t + T_sw/2);
  Modelica.Blocks.Logical.Not iA;
  Modelica.Blocks.Logical.Not iB;
  Modelica.Blocks.Logical.Not iC;
  Modelica.Blocks.Logical.Not iD;
  
  Modelica.Blocks.Continuous.FirstOrder pAvg(T=20e-6, y_start=0);
  Modelica.Blocks.Sources.RealExpression pRaw(y=pSec.power);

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
  connect(L.n, T1.p1);         // L -> T1 primary +
  connect(T1.n1, SpBt.n);      // T1 primary - -> nB

  // Secondary bridge
  connect(Vs.p, SsCt.p);
  connect(SsCt.n, SsCb.p);     // node nC
  connect(SsCb.n, pSec.nc);    // route Vs return through PowerSensor current path
  connect(pSec.pc, Vs.n);
  connect(Vs.p, SsDt.p);
  connect(SsDt.n, SsDb.p);     // node nD
  connect(SsDb.n, pSec.nc);
  connect(Vs.n, gnd_s.p);

  // Transformer secondary -> bridge AC nodes
  connect(T1.p2, SsCt.n);      // T1 sec + -> nC
  connect(T1.n2, SsDt.n);      // T1 sec - -> nD

  // Power sensor voltage taps across Vs
  connect(pSec.pv, Vs.p);
  connect(pSec.nv, Vs.n);
  connect(pRaw.y, pAvg.u);

  // Gate wiring
  connect(gpA.y, SpAt.control);
  connect(gpA.y, iA.u);  connect(iA.y, SpAb.control);
  connect(gpB.y, SpBt.control);
  connect(gpB.y, iB.u);  connect(iB.y, SpBb.control);
  connect(gsC.y, SsCt.control);
  connect(gsC.y, iC.u);  connect(iC.y, SsCb.control);
  connect(gsD.y, SsDt.control);
  connect(gsD.y, iD.u);  connect(iD.y, SsDb.control);
  
  

end DabOpenLoop;