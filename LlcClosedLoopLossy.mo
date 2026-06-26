model LlcClosedLoopLossy
  parameter Real Vin_val   = 800      "PV string DC bus (V)";
  parameter Real Vref_val  = 400       "target output voltage (V)";
  parameter Real f_min     = 100000    "min sw freq (Hz)";
  parameter Real f_max     = 200000   "max sw freq (Hz)";
  parameter Real Lr_val    = 15e-6;
  parameter Real Cr_val    = 169e-9;
  parameter Real Lm_val    = 75e-6;
  parameter Real n_val     = 1;
  parameter Real Co_val    = 100e-6;
  parameter Real Rload_val = 5;
  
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

  // Power stage (same as open-loop)
  Modelica.Electrical.Analog.Sources.ConstantVoltage Vin(V=Vin_val);
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch QH(Ron = Ron_sw);
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch QL(Ron = Ron_sw);
  Modelica.Electrical.Analog.Basic.Inductor Lr(L=Lr_val, i(start=0, fixed=true));
  Modelica.Electrical.Analog.Basic.Capacitor Cr(C=Cr_val, v(start=0, fixed=true));
  Modelica.Electrical.Analog.Basic.Inductor Lm(L=Lm_val, i(start=0, fixed=true));
  Modelica.Electrical.Analog.Ideal.IdealTransformer T1(n=n_val);
  Modelica.Electrical.Analog.Ideal.IdealDiode D1(Vknee = Vf_diode, Ron = Ron_diode);
  Modelica.Electrical.Analog.Ideal.IdealDiode D2(Vknee = Vf_diode, Ron = Ron_diode);
  Modelica.Electrical.Analog.Ideal.IdealDiode D3(Vknee = Vf_diode, Ron = Ron_diode);
  Modelica.Electrical.Analog.Ideal.IdealDiode D4(Vknee = Vf_diode, Ron = Ron_diode);
  Modelica.Electrical.Analog.Basic.Capacitor Co(C=Co_val, v(start=0, fixed=true));
  Modelica.Electrical.Analog.Basic.VariableResistor Rload;
  Modelica.Blocks.Sources.RealExpression RloadCmd(y = 1e6);
  Modelica.Electrical.Analog.Basic.Ground gnd_pri;
  Modelica.Electrical.Analog.Basic.Ground gnd_sec;
  Modelica.Electrical.Analog.Sensors.VoltageSensor voSense;

  // Control loop
  Modelica.Blocks.Sources.Constant Vref(k=Vref_val);
  Modelica.Blocks.Continuous.FirstOrder vFilt(T=1e-4, y_start=0);
  Modelica.Blocks.Continuous.LimPID pi(
    controllerType=Modelica.Blocks.Types.SimpleController.PI,
    k=0.03, Ti=2e-4, yMax=1, yMin=0, y_start=0);
  // Variable-frequency oscillator: pi.y in [0,1] maps linearly to f in [f_max, f_min]
  Modelica.Blocks.Sources.Constant fMax(k=f_max);
  Modelica.Blocks.Math.Add freqMap(k1=1, k2=-(f_max - f_min));
  Modelica.Blocks.Continuous.Integrator phaseAcc(k=1, y_start=0);
  Modelica.Blocks.Sources.BooleanExpression pwmH(y = mod(phaseAcc.y, 1.0) < 0.5);
  Modelica.Blocks.Logical.Not invQH;
  
  Modelica.Electrical.Analog.Basic.Resistor RLr(R = R_L_dcr);
  Modelica.Electrical.Analog.Basic.Resistor Rxfm_pri_LLC(R = R_xfm_pri);
  Modelica.Electrical.Analog.Basic.Resistor Rxfm_sec_LLC(R = R_xfm_sec);
  Modelica.Electrical.Analog.Basic.Resistor Rxfm_core_LLC(R = R_core);
  Modelica.Electrical.Analog.Basic.Resistor RCo(R = R_C_esr);
  Modelica.Electrical.Analog.Sources.SignalCurrent iSwLoss;
  Modelica.Blocks.Sources.RealExpression iSwLossCmd(
    y = 2 * abs(Lr.i) * t_trans_zvs * freqMap.y);     // LLC has ZVS — use zvs transition
  Modelica.Electrical.Analog.Sensors.PowerSensor pIn;
  Modelica.Electrical.Analog.Sensors.PowerSensor pOut;
  Modelica.Blocks.Continuous.FirstOrder pInAvg(T = 1e-2);
  Modelica.Blocks.Continuous.FirstOrder pOutAvg(T = 1e-2);
  Modelica.Blocks.Sources.RealExpression eta(
    y = pOutAvg.y / max(pInAvg.y, 1));

equation
  connect(RloadCmd.y, Rload.R);
  // ── Half-bridge primary (UNCHANGED) ──
  //connect(Vin.p, QH.p);
  connect(QH.n, QL.p);
  connect(QL.n, Vin.n);
  connect(Vin.n, gnd_pri.p);

  // ── Resonant tank + transformer ──
  connect(QH.n, Lr.p);
  // DELETED: connect(Lr.n, Cr.p);   ← spliced with RLr
  connect(Lr.n, RLr.p);
  connect(RLr.n, Cr.p);

  // DELETED: connect(Cr.n, T1.p1);  ← spliced with Rxfm_pri_LLC
  connect(Cr.n, Rxfm_pri_LLC.p);
  connect(Rxfm_pri_LLC.n, T1.p1);

  // Lm + core loss in parallel across primary (parallel = no deletion)
  connect(Lm.p, T1.p1);
  connect(Lm.n, T1.n1);
  connect(Rxfm_core_LLC.p, T1.p1);
  connect(Rxfm_core_LLC.n, T1.n1);
  connect(T1.n1, gnd_pri.p);

  // ── Secondary: splice Rxfm_sec_LLC on T1.p2 side ──
  // DELETED: connect(T1.p2, D1.p);
  // DELETED: connect(D2.n, T1.p2);
  connect(T1.p2, Rxfm_sec_LLC.p);
  connect(Rxfm_sec_LLC.n, D1.p);
  connect(Rxfm_sec_LLC.n, D2.n);

  connect(T1.n2, D3.p);          // (other sec terminal — no resistor here; lump all sec R into one)
  connect(D4.n, T1.n2);
  connect(gnd_sec.p, D2.p);
  connect(gnd_sec.p, D4.p);

  // ── Output rail: splice RCo between Co and rail, splice pOut between rail and Rload ──
  // DELETED: connect(D1.n, Co.p);
  // DELETED: connect(D3.n, Co.p);
  // DELETED: connect(Co.p, Rload.p);
  // DELETED: connect(voSense.p, Co.p);
  // New rail node = {D1.n, D3.n, voSense.p, pOut.pc, RCo.n}
  connect(D1.n, pOut.pc);
  connect(D3.n, pOut.pc);
  connect(voSense.p, pOut.pc);
  connect(RCo.n, pOut.pc);
  connect(RCo.p, Co.p);
  connect(Co.n, gnd_sec.p);
  connect(pOut.nc, Rload.p);
  connect(pOut.pv, pOut.pc);       // measure rail-to-load_n
  connect(pOut.nv, Rload.n);
  connect(Rload.n, gnd_sec.p);
  connect(voSense.n, gnd_sec.p);

  // ── Control wiring (UNCHANGED) ──
  connect(voSense.v, vFilt.u);
  connect(vFilt.y, pi.u_m);
  connect(Vref.y, pi.u_s);
  connect(fMax.y, freqMap.u1);
  connect(pi.y, freqMap.u2);
  connect(freqMap.y, phaseAcc.u);
  connect(pwmH.y, QH.control);
  connect(pwmH.y, invQH.u);
  connect(invQH.y, QL.control);

  // ── pIn at Vin (splice between Vin.p and QH.p) ──
  // DELETED: connect(Vin.p, QH.p);  ← REMOVE the line at the top of this block too
  connect(Vin.p, pIn.pc);
  connect(pIn.nc, QH.p);
  connect(pIn.pv, Vin.p);
  connect(pIn.nv, Vin.n);

  // ── Switching loss (parallel current source on input — no deletion) ──
  connect(iSwLoss.p, QH.p);
  connect(iSwLoss.n, Vin.n);
  connect(iSwLossCmd.y, iSwLoss.i);

  // ── Power accounting ──
  connect(pIn.power, pInAvg.u);
  connect(pOut.power, pOutAvg.u);
end LlcClosedLoopLossy;