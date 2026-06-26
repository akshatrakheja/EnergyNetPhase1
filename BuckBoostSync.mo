model BuckBoostSync
  // ─── Power stage ───
  Modelica.Electrical.Analog.Sources.ConstantVoltage Vbp(V=48);
  Modelica.Electrical.Analog.Sources.ConstantVoltage Vbat(V=24);
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SH;
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SL;
  Modelica.Electrical.Analog.Basic.Inductor L(L=100e-6, i(start=0, fixed=true));
  Modelica.Electrical.Analog.Sensors.CurrentSensor iSense;
  Modelica.Electrical.Analog.Basic.Ground gnd;

  // ─── Control (current mode) ───
  Modelica.Blocks.Sources.Constant Iref(k=2);   // +2 A = charging, flip sign to discharge
  Modelica.Blocks.Continuous.FirstOrder iFilt(
    T=1e-4, initType=Modelica.Blocks.Types.Init.InitialOutput, y_start=0);
  Modelica.Blocks.Continuous.LimPID pi(
    controllerType=Modelica.Blocks.Types.SimpleController.PI,
    k=0.05, Ti=2e-4, yMax=1, yMin=0,
    initType=Modelica.Blocks.Types.Init.InitialOutput, y_start=0.5);
  Modelica.Blocks.Sources.SawTooth saw(period=10e-6, amplitude=1, offset=0);
  Modelica.Blocks.Logical.Greater cmp;
  Modelica.Blocks.Logical.Not invHi;

equation
  // Half-bridge
  connect(Vbp.p, SH.p);
  connect(SH.n, SL.p);
  connect(SL.n, gnd.p);
  connect(Vbp.n, gnd.p);
  // Inductor path from switch node to battery
  connect(SH.n, L.p);
  connect(L.n, iSense.p);
  connect(iSense.n, Vbat.p);
  connect(Vbat.n, gnd.p);
  // Control
  connect(Iref.y, pi.u_s);
  connect(iSense.i, iFilt.u);
  connect(iFilt.y, pi.u_m);
  connect(pi.y, cmp.u1);
  connect(saw.y, cmp.u2);
  connect(cmp.y, SH.control);
  connect(cmp.y, invHi.u);
  connect(invHi.y, SL.control);
end BuckBoostSync;