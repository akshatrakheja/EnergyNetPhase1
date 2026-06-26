model DabClosedLoopLossy
  // Parameters
  parameter Real Vp_val   = 400;
  parameter Real Vs_val   = 400;
  parameter Real fsw      = 100e3;
  parameter Real L_val    = 30e-6;
  parameter Real n_val    = 1;
  parameter Real Pref_val = 6000  "commanded power, W (+ve = P -> S)";
  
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

  // DC sources
  Modelica.Electrical.Analog.Sources.ConstantVoltage Vp(V=Vp_val);
  Modelica.Electrical.Analog.Sources.ConstantVoltage Vs(V=Vs_val);
  Modelica.Electrical.Analog.Basic.Ground gnd_p;
  Modelica.Electrical.Analog.Basic.Ground gnd_s;

  // Primary full-bridge
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SpAt(Ron = Ron_sw);
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SpAb(Ron = Ron_sw);
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SpBt(Ron = Ron_sw);
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SpBb(Ron = Ron_sw);

  // Link
  Modelica.Electrical.Analog.Basic.Inductor L(L=L_val, i(start=0, fixed=true));
  Modelica.Electrical.Analog.Ideal.IdealTransformer T1(n=n_val);

  // Secondary full-bridge
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SsCt(Ron = Ron_sw);
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SsCb(Ron = Ron_sw);
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SsDt(Ron = Ron_sw);
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SsDb(Ron = Ron_sw);

  // Power measurement + averaging
  Modelica.Electrical.Analog.Sensors.PowerSensor pSec;
  Modelica.Blocks.Sources.RealExpression pRaw(y=pSec.power);
  Modelica.Blocks.Continuous.FirstOrder pAvg(T=50e-6, y_start=0);

  // Control: PI on power
  //Modelica.Blocks.Sources.Constant Pref(k=Pref_val);
  // swap the power setpoint Constant for:
  Modelica.Blocks.Sources.RealExpression Pref(y = 0);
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
  
  Modelica.Electrical.Analog.Basic.Resistor RLdab(R = R_L_dcr);
  Modelica.Electrical.Analog.Basic.Resistor Rxfm_pri_DAB(R = R_xfm_pri);
  Modelica.Electrical.Analog.Basic.Resistor Rxfm_sec_DAB(R = R_xfm_sec);
  Modelica.Electrical.Analog.Basic.Resistor Rxfm_core_DAB(R = R_core);
  Modelica.Electrical.Analog.Sources.SignalCurrent iSwLoss;
  Modelica.Blocks.Sources.RealExpression iSwLossCmd(
    y = 8 * abs(L.i) * 20e-9 * 100e3);                // 8 switches, partial ZVS so 20 ns
  Modelica.Electrical.Analog.Sensors.PowerSensor pPri;
  Modelica.Blocks.Continuous.FirstOrder pPriAvg(T = 1e-3);
  // (you already have pAvg on pSec — keep it as pSecAvg)
  Modelica.Blocks.Sources.RealExpression eta(
    y = pAvg.y / max(pPriAvg.y, 1));        // both filtered by inner FirstOrder

equation
  // ============================================================
  // PRIMARY DC SIDE + INPUT POWER SENSOR SPLICE
  // ============================================================
  // Original lossless version probably had:
  // connect(Vp.p, SpAt.p);
  // connect(Vp.p, SpBt.p);
  //
  // Delete those and splice pPri between Vp.p and the primary top rail.

  connect(Vp.p, pPri.pc);
  connect(pPri.nc, SpAt.p);
  connect(pPri.nc, SpBt.p);

  connect(pPri.pv, Vp.p);
  connect(pPri.nv, Vp.n);

  // Primary negative rail
  connect(Vp.n, SpAb.n);
  connect(Vp.n, SpBb.n);
  connect(Vp.n, gnd_p.p);
  
  // Leg A midpoint = SpAt.n / SpAb.p
  connect(SpAt.n, SpAb.p);
  // Leg B midpoint = SpBt.n / SpBb.p
  connect(SpBt.n, SpBb.p);
  
  
  // Original lossless version probably had:
  
  // connect(SpAt.n, L.p);
  
  // connect(L.n, T1.p1);
  
  // connect(T1.n1, SpBt.n);
  
  //
  
  // Keep SpAt.n -> L.p.
  
  // Delete L.n -> T1.p1 and replace with:
  
  // L.n -> RLdab -> Rxfm_pri_DAB -> T1.p1.
  
  connect(SpAt.n, L.p);
  
  connect(L.n, RLdab.p);
  
  connect(RLdab.n, Rxfm_pri_DAB.p);
  
  connect(Rxfm_pri_DAB.n, T1.p1);
  
  connect(T1.n1, SpBt.n);
  
  // TRANSFORMER CORE LOSS
  // ============================================================
  // Core loss is parallel across the primary winding.
  // Parallel addition = no original connection deleted.
  connect(Rxfm_core_DAB.p, T1.p1);
  connect(Rxfm_core_DAB.n, T1.n1);
  
  
  // SECONDARY FULL-BRIDGE DC RAILS + OUTPUT POWER SENSOR SPLICE
  
  // ============================================================
  
  // Original lossless version may have connected secondary bottom
  
  // switch returns straight to Vs.n:
  
  //
  
  // connect(SsCb.n, Vs.n);
  
  // connect(SsDb.n, Vs.n);
  
  //
  
  // Delete those and splice pSec in the return path.
  
  connect(Vs.p, SsCt.p);
  connect(Vs.p, SsDt.p);
  connect(SsCb.n, pSec.nc);
  connect(SsDb.n, pSec.nc);
  connect(pSec.pc, Vs.n);
  connect(pSec.pv, Vs.p);
  connect(pSec.nv, Vs.n);
  connect(Vs.n, gnd_s.p);
  
  
  // SECONDARY FULL-BRIDGE MIDPOINTS WITH SECONDARY WINDING LOSS
  // Original lossless version probably had:
  // connect(T1.p2, SsCt.n);
  // connect(T1.p2, SsCb.p);
  // connect(T1.n2, SsDt.n);
  // connect(T1.n2, SsDb.p);
  // We splice Rxfm_sec_DAB on the T1.p2 side only.
  // Delete T1.p2 direct connections and replace with:
  // T1.p2 -> Rxfm_sec_DAB -> secondary leg C midpoint.
  connect(T1.p2, Rxfm_sec_DAB.p);
  connect(Rxfm_sec_DAB.n, SsCt.n);
  connect(Rxfm_sec_DAB.n, SsCb.p);
  
  // Other secondary terminal directly to leg D midpoint
  connect(T1.n2, SsDt.n);
  connect(T1.n2, SsDb.p);
  
  // SWITCHING LOSS ACCOUNTANT
  // ============================================================
  // This is a parallel current draw on the input rail.
  // No original connection deleted.
  connect(iSwLoss.p, Vp.p);
  connect(iSwLoss.n, Vp.n);
  connect(iSwLossCmd.y, iSwLoss.i);
  
  // POWER ACCOUNTING
  // ============================================================
  connect(pPri.power, pPriAvg.u);
  connect(pSec.power, pAvg.u);
  
  // POWER CONTROL LOOP
  // ============================================================
  connect(Pref.y, pi.u_s);
  connect(pAvg.y, pi.u_m);
  connect(pi.y, dCmd.u);
  
  // PHASE ACCUMULATOR / GATE CONTROL
  // ============================================================
  // Adjust names here if your BooleanExpressions are named differently.
  //
  // Typical meanings:
  // gPri.y = primary bridge square wave
  // invPri.y = inverse of primary square wave
  // gSec.y = secondary bridge square wave, phase-shifted by dCmd.y
  // invSec.y = inverse of secondary square wave  
  connect(one.y, phaseAcc.u);

  // Primary bridge
  connect(gA.y, SpAt.control);
  connect(gA.y, SpBb.control);
  connect(gA.y, gB.u);
  connect(gB.y, SpAb.control);
  connect(gB.y, SpBt.control);
  
  // Secondary bridge
  connect(gC.y, SsCt.control);
  connect(gC.y, SsDb.control);
  connect(gC.y, gD.u);
  connect(gD.y, SsCb.control);
  connect(gD.y, SsDt.control);
end DabClosedLoopLossy;