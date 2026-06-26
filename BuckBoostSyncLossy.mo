model BuckBoostSyncLossy
  // ─── Power stage ───
  Modelica.Electrical.Analog.Sources.ConstantVoltage Vbp(V=400);
  Modelica.Electrical.Analog.Sources.ConstantVoltage Vbat(V=200);
  //Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SH();
  //Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SL();
  
  Modelica.Electrical.Analog.Basic.Inductor L(L=470e-6, i(start=0, fixed=true));
  Modelica.Electrical.Analog.Sensors.CurrentSensor iSense;
  Modelica.Electrical.Analog.Basic.Ground gnd;

  // ─── Control (current mode) ───
  Modelica.Blocks.Sources.RealExpression Iref(y=0);
  //Modelica.Blocks.Sources.RealExpression Iref(y = if time < 0.03 then 12.5 else 25);   // +2 A = charging, flip sign to discharge
  Modelica.Blocks.Continuous.FirstOrder iFilt(
    T=1e-4, initType=Modelica.Blocks.Types.Init.InitialOutput, y_start=0);
  Modelica.Blocks.Continuous.LimPID pi(
    controllerType=Modelica.Blocks.Types.SimpleController.PI,
    k=0.02, Ti=2e-4, yMax=1, yMin=0,
    initType=Modelica.Blocks.Types.Init.InitialOutput, y_start=0.5);
  Modelica.Blocks.Sources.SawTooth saw(period=10e-6, amplitude=1, offset=0);
  Modelica.Blocks.Logical.Greater cmp;
  Modelica.Blocks.Logical.Not invHi;
  Modelica.Electrical.Analog.Basic.Resistor RL(R = R_L_dcr);
  Modelica.Electrical.Analog.Sources.SignalCurrent iSwLoss;
  Modelica.Blocks.Sources.RealExpression iSwLossCmd(
    y = 2 * abs(iSense.i) * t_trans_hs * 100e3);
  Modelica.Electrical.Analog.Sensors.PowerSensor pIn;
  Modelica.Electrical.Analog.Sensors.PowerSensor pOut;
  Modelica.Blocks.Continuous.FirstOrder pInAvg(T = 1e-3, y_start = 0);
  Modelica.Blocks.Continuous.FirstOrder pOutAvg(T = 1e-3, y_start = 0);
  Modelica.Blocks.Sources.RealExpression eta(
    y = pOutAvg.y / max(abs(pInAvg.y), 1));
  
  // ===== Loss parameters (common) =====
  parameter Modelica.Units.SI.Resistance Ron_sw     = 50e-3   "MOSFET on-resistance";
  parameter Modelica.Units.SI.Resistance R_L_dcr    = 10e-3   "inductor DCR (small inductor)";
  parameter Modelica.Units.SI.Resistance R_L_dcr_hi = 50e-3   "inductor DCR (mH-class)";
  parameter Modelica.Units.SI.Resistance R_C_esr    = 10e-3   "electrolytic cap ESR";
  parameter Modelica.Units.SI.Resistance R_xfm_pri  = 50e-3   "transformer primary winding";
  parameter Modelica.Units.SI.Resistance R_xfm_sec  = 30e-3   "transformer secondary winding";
  parameter Modelica.Units.SI.Resistance R_core     = 5e3     "core loss as parallel R across primary";
  parameter Modelica.Units.SI.Voltage    Vf_diode   = 0.7     "diode forward drop";
  parameter Modelica.Units.SI.Resistance Ron_diode  = 10e-3   "diode on-state R";
  parameter Modelica.Units.SI.Time       t_trans_hs = 50e-9   "hard-switched transition";
  parameter Modelica.Units.SI.Time       t_trans_zvs= 10e-9   "soft-switched (ZVS) transition";
  
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SH(Ron = Ron_sw);
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SL(Ron = Ron_sw);
equation
  // --- Half-bridge ---
  connect(SH.n, SL.p);          // switch node
  connect(SL.n, gnd.p);
  connect(Vbp.n, gnd.p);
  connect(SH.n, L.p);
  connect(Vbat.n, gnd.p);

  // --- Control (unchanged) ---
  connect(Iref.y, pi.u_s);
  connect(iSense.i, iFilt.u);
  connect(iFilt.y, pi.u_m);
  connect(pi.y, cmp.u1);
  connect(saw.y, cmp.u2);
  connect(cmp.y, SH.control);
  connect(cmp.y, invHi.u);
  connect(invHi.y, SL.control);

  // --- Loss-retrofit additions ---
  connect(Vbp.p, pIn.pc);       connect(pIn.nc, SH.p);
  connect(pIn.pv, Vbp.p);       connect(pIn.nv, Vbp.n);
  connect(L.n, RL.p);
  connect(RL.n, iSense.p);
  connect(iSense.n, pOut.pc);   connect(pOut.nc, Vbat.p);
  connect(pOut.pv, Vbat.p);     connect(pOut.nv, Vbat.n);
  connect(iSwLoss.p, SH.p);    connect(iSwLoss.n, Vbp.n);
  connect(iSwLossCmd.y, iSwLoss.i);
  connect(pIn.power, pInAvg.u);
  connect(pOut.power, pOutAvg.u);
end BuckBoostSyncLossy;