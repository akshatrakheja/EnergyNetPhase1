model FullStackPortLossy
  // ===== Operating point =====
  parameter Real Vbp        = 400  "Backplane DC voltage (V)";
  parameter Real Vlink_ref  = 400  "DC link voltage setpoint (V)";
  parameter Real Vg_rms     = 230  "Grid RMS — IN/UK 230, US-split 240, US-120 120";
  parameter Real fg_nominal = 50   "Grid nominal frequency (Hz)";
  parameter Real Pref_val   = 3000 "Active power dispatch (W); +ve = export";

  // ===== DAB stage =====
  parameter Real fsw_dab = 100e3;
  parameter Real L_dab   = 30e-6;
  parameter Real n_xfm   = 1;

  // ===== DC link =====
  parameter Real Clink_val = 2e-3 "DC link cap (F)";

  // ===== Inverter stage + LCL =====
  parameter Real fsw_inv = 10e3;
  parameter Real L1_val  = 1e-3   "LCL inverter-side L";
  parameter Real Cf_val  = 10e-6  "LCL shunt cap";
  parameter Real Rd_val  = 0.5    "LCL damping resistor";
  parameter Real L2_val  = 0.5e-3 "LCL grid-side L";

  // ===== Grid impedance =====
  parameter Real Lg_val  = 0.5e-3;
  parameter Real Rg_val  = 0.05;

  // ===== Soft start =====
  parameter Real t_inv_enable = 0.03;
  parameter Real t_pref_ramp  = 0.02;

  // ===== Derived =====
  parameter Real Vg_peak   = Vg_rms*sqrt(2);
  parameter Real omega_nom = 2*Modelica.Constants.pi*fg_nominal;

  // ===== PLL tuning =====
  parameter Real k_sogi = 1.414;
  parameter Real k_pll  = 100;
  parameter Real Ti_pll = 0.05;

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
 


  // ===== Backplane & ground =====
  Modelica.Electrical.Analog.Sources.ConstantVoltage Vbp_src(V=Vbp);
  Modelica.Electrical.Analog.Basic.Ground gnd;
  Modelica.Electrical.Analog.Basic.Ground gndAC;

  // ===== DAB primary bridge (Ron added) =====
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SpAt(Ron = Ron_sw);
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SpAb(Ron = Ron_sw);
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SpBt(Ron = Ron_sw);
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SpBb(Ron = Ron_sw);
  Modelica.Electrical.Analog.Basic.Inductor Ldab(L=L_dab, i(start=0, fixed=true));
  Modelica.Electrical.Analog.Ideal.IdealTransformer T1(n=n_xfm);

  // ===== DAB secondary bridge (Ron added) =====
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SsCt(Ron = Ron_sw);
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SsCb(Ron = Ron_sw);
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SsDt(Ron = Ron_sw);
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SsDb(Ron = Ron_sw);

  // ===== DC link =====
  Modelica.Electrical.Analog.Basic.Capacitor Clink(C=Clink_val, v(start=Vlink_ref, fixed=true));
  Modelica.Electrical.Analog.Sensors.VoltageSensor vLinkSense;

  // ===== Inverter bridge (Ron added) =====
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SiAt(Ron = Ron_sw);
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SiAb(Ron = Ron_sw);
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SiBt(Ron = Ron_sw);
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SiBb(Ron = Ron_sw);

  // ===== LCL filter =====
  Modelica.Electrical.Analog.Basic.Inductor L1(L=L1_val, i(start=0, fixed=true));
  Modelica.Electrical.Analog.Basic.Resistor Rd(R=Rd_val);
  Modelica.Electrical.Analog.Basic.Capacitor Cf(C=Cf_val, v(start=0, fixed=true));
  Modelica.Electrical.Analog.Basic.Inductor L2(L=L2_val, i(start=0, fixed=true));

  // ===== Grid impedance + source =====
  Modelica.Electrical.Analog.Basic.Inductor Lg(L=Lg_val);
  Modelica.Electrical.Analog.Basic.Resistor Rg(R=Rg_val);
  Modelica.Electrical.Analog.Sources.SineVoltage Vg(V=Vg_peak, f=fg_nominal);
  Modelica.Electrical.Analog.Sensors.VoltageSensor vGridSense;
  Modelica.Electrical.Analog.Sensors.CurrentSensor iGridSense;
  Modelica.Electrical.Analog.Sensors.PowerSensor pGridSense;
  Modelica.Blocks.Sources.RealExpression pRaw(y=pGridSense.power);
  Modelica.Blocks.Continuous.FirstOrder pAvg(T=2e-3, y_start=0);

  // ===== Loss components (NEW) =====
  Modelica.Electrical.Analog.Basic.Resistor RLdab(R = R_L_dcr);
  Modelica.Electrical.Analog.Basic.Resistor Rxfm_pri_FS(R = R_xfm_pri);
  Modelica.Electrical.Analog.Basic.Resistor Rxfm_sec_FS(R = R_xfm_sec);
  Modelica.Electrical.Analog.Basic.Resistor Rxfm_core_FS(R = R_core);
  Modelica.Electrical.Analog.Basic.Resistor RClink(R = R_C_esr);
  Modelica.Electrical.Analog.Basic.Resistor RCf(R = R_C_esr);
  Modelica.Electrical.Analog.Basic.Resistor RL1(R = R_L_dcr_hi);
  Modelica.Electrical.Analog.Basic.Resistor RL2(R = R_L_dcr_hi);

  // Two switching-loss accountants
  Modelica.Electrical.Analog.Sources.SignalCurrent iSwLossDab;
  Modelica.Blocks.Sources.RealExpression iSwLossDabCmd(
    y = 8 * abs(Ldab.i) * 20e-9 * fsw_dab);          // 8 DAB switches, partial ZVS 20 ns
  Modelica.Electrical.Analog.Sources.SignalCurrent iSwLossInv;
  Modelica.Blocks.Sources.RealExpression iSwLossInvCmd(
    y = 4 * abs(L1.i) * t_trans_hs * fsw_inv);        // 4 inverter switches, hard-switched 50 ns

  // Input power sensor + efficiency
  Modelica.Electrical.Analog.Sensors.PowerSensor pBp;
  Modelica.Blocks.Continuous.FirstOrder pBpAvg(T=25e-3, y_start=0);  
  Modelica.Blocks.Sources.RealExpression eta(
    y = pAvg.y / max(abs(pBpAvg.y), 1));

  // ===== Dispatch ramp =====
  //Modelica.Blocks.Sources.Ramp Pref(
  //  height=Pref_val, duration=t_pref_ramp, offset=0, startTime=t_inv_enable);
  Modelica.Blocks.Sources.RealExpression Pref(y = 0);
  Modelica.Blocks.Sources.RealExpression IpkRefSig(y = Pref.y*sqrt(2)/Vg_rms);

  // ===== DAB outer loop: PI on Vlink → phase shift =====
  Modelica.Blocks.Sources.Constant VlinkRef(k=Vlink_ref);
  Modelica.Blocks.Continuous.LimPID piVlink(
    controllerType=Modelica.Blocks.Types.SimpleController.PI,
    k=0.002, Ti=30e-3, yMax=0.1, yMin=-0.1, y_start=0);
  Modelica.Blocks.Continuous.FirstOrder dCmd(T=50e-6, y_start=0);

  // ===== DAB master phase accumulator (VCO) =====
  Modelica.Blocks.Sources.Constant one(k=1);
  Modelica.Blocks.Continuous.Integrator phiAccDab(k=fsw_dab, y_start=0);
  Modelica.Blocks.Sources.BooleanExpression gpA(y=mod(phiAccDab.y, 1.0) < 0.5);
  Modelica.Blocks.Sources.BooleanExpression gsC(y=mod(phiAccDab.y - dCmd.y, 1.0) < 0.5);
  Modelica.Blocks.Logical.Not gpA_inv;
  Modelica.Blocks.Logical.Not gsC_inv;

  // ===== Inverter current control =====
  Modelica.Blocks.Sources.RealExpression iRef(y = IpkRefSig.y * sin(theta));
  Modelica.Blocks.Sources.RealExpression mFF(
    y = (Vg_peak*sin(theta) + (L1_val + L2_val + Lg_val)*IpkRefSig.y*omegaPLL*cos(theta))/Vlink_ref);
  //Modelica.Blocks.Continuous.LimPID piI(
  //  controllerType=Modelica.Blocks.Types.SimpleController.PI,
  //  k=5e-4, Ti=2e-3, yMax=0.3, yMin=-0.3, y_start=0);
  Modelica.Blocks.Math.Add mTotal(k1=1, k2=1);
  Modelica.Blocks.Nonlinear.Limiter mSat(uMax=1, uMin=-1);
  Modelica.Blocks.Sources.SawTooth saw(amplitude=2, period=1/fsw_inv, offset=-1);
  Modelica.Blocks.Logical.Greater cmp;

  // ===== Inverter gating (with soft-start enable) =====
  Modelica.Blocks.Sources.BooleanStep enable(startTime=t_inv_enable);
  Modelica.Blocks.Sources.BooleanExpression gateSiAt(y = enable.y and cmp.y);
  Modelica.Blocks.Sources.BooleanExpression gateSiAb(y = enable.y and not cmp.y);
  Modelica.Blocks.Sources.BooleanExpression gateSiBt(y = enable.y and not cmp.y);
  Modelica.Blocks.Sources.BooleanExpression gateSiBb(y = enable.y and cmp.y);
  
  Modelica.Blocks.Continuous.FirstOrder vLinkFilt(T=8e-3, y_start=Vlink_ref);
  Modelica.Blocks.Sources.RealExpression dabFF(
    y = Pref.y * fsw_dab * L_dab * n_xfm / (Vbp * Vlink_ref));
  Modelica.Blocks.Math.Add dabSum(k1=1, k2=1);

  // ===== PLL state =====
  Real vAlpha(start=0, fixed=true);
  Real vBeta(start=0, fixed=true);
  Real theta(start=0, fixed=true);
  Real omegaPLL;
  Real vd;
  Real vq;
  Real vqInt(start=0, fixed=true);
  parameter Real kp_i = 5e-4;
  parameter Real kr_i = 3.0;    // resonant gain at 50 Hz — tune 1–5
  parameter Real wc_i = 5.0;    // resonance bandwidth (rad/s), keeps it stable
  
  Real prX1(start=0, fixed=true);
  Real prX2(start=0, fixed=true);
  Real eI;
  Real mPR;
  
  Modelica.Blocks.Sources.RealExpression mPRsig(y = mPR);

equation
  eI = iRef.y - iGridSense.i;
  der(prX1) = prX2;
  der(prX2) = -omega_nom^2*prX1 - 2*wc_i*prX2 + eI;
  mPR = kp_i*eI + kr_i*(2*wc_i*prX2);   // gain ≈ kr_i at exactly 50 Hz
  // ---------- Backplane input power sensor splice ----------
  // Original: connect(Vbp_src.p, SpAt.p); connect(Vbp_src.p, SpBt.p);
  // Splice pBp between Vbp_src.p and the DAB primary top rail.
  connect(Vbp_src.p, pBp.pc);
  connect(pBp.nc, SpAt.p);
  connect(pBp.nc, SpBt.p);
  connect(pBp.pv, Vbp_src.p);
  connect(pBp.nv, Vbp_src.n);

  // ---------- DAB primary bridge ----------
  connect(SpAt.n, SpAb.p);
  connect(SpAb.n, Vbp_src.n);
  connect(SpBt.n, SpBb.p);
  connect(SpBb.n, Vbp_src.n);
  connect(Vbp_src.n, gnd.p);

  // ---------- DAB inductor + DCR + primary winding ----------
  // Original: connect(SpAt.n, Ldab.p); connect(Ldab.n, T1.p1); connect(SpBt.n, T1.n1);
  // Splice RLdab + Rxfm_pri_FS between Ldab.n and T1.p1.
  connect(SpAt.n, Ldab.p);
  connect(Ldab.n, RLdab.p);
  connect(RLdab.n, Rxfm_pri_FS.p);
  connect(Rxfm_pri_FS.n, T1.p1);
  connect(SpBt.n, T1.n1);

  // Core loss parallel across primary
  connect(Rxfm_core_FS.p, T1.p1);
  connect(Rxfm_core_FS.n, T1.n1);

  // ---------- DAB secondary bridge across DC link ----------
  // Link positive rail = RClink.n (cap behind ESR). Negative rail = Clink.n.
  connect(Clink.p, RClink.p);
  connect(RClink.n, SsCt.p);
  connect(SsCt.n, SsCb.p);
  connect(SsCb.n, Clink.n);
  connect(RClink.n, SsDt.p);
  connect(SsDt.n, SsDb.p);
  connect(SsDb.n, Clink.n);

  // Secondary winding resistance on T1.p2 side
  connect(T1.p2, Rxfm_sec_FS.p);
  connect(Rxfm_sec_FS.n, SsCt.n);
  connect(T1.n2, SsDt.n);

  // ---------- Link sensor (reads the rail the bridges see) ----------
  connect(vLinkSense.p, Clink.p);
  connect(vLinkSense.n, Clink.n);

  // ---------- Inverter bridge across DC link rail ----------
  connect(RClink.n, SiAt.p);
  connect(SiAt.n, SiAb.p);
  connect(SiAb.n, Clink.n);
  connect(RClink.n, SiBt.p);
  connect(SiBt.n, SiBb.p);
  connect(SiBb.n, Clink.n);

  // ---------- LCL + grid path with inductor DCRs ----------
  // L1 DCR: splice RL1 between L1.n and the LCL midpoint (L2.p / Rd.p).
  connect(SiAt.n, L1.p);
  connect(L1.n, RL1.p);
  connect(RL1.n, L2.p);
  connect(RL1.n, Rd.p);
  // Cf branch ESR: splice RCf between Rd.n and Cf.p.
  connect(Rd.n, RCf.p);
  connect(RCf.n, Cf.p);
  connect(Cf.n, SiBt.n);
  // L2 DCR: splice RL2 between L2.n and iGridSense.p.
  connect(L2.n, RL2.p);
  connect(RL2.n, iGridSense.p);
  connect(iGridSense.n, pGridSense.pc);
  connect(pGridSense.nc, Lg.p);
  connect(Lg.n, Rg.p);
  connect(Rg.n, Vg.p);
  connect(Vg.n, SiBt.n);

  // ---------- Sensor taps ----------
  connect(vGridSense.p, Vg.p);
  connect(vGridSense.n, Vg.n);
  connect(pGridSense.pv, Vg.p);
  connect(pGridSense.nv, Vg.n);
  connect(pRaw.y, pAvg.u);

  // ---------- Switching loss accountants ----------
  // DAB side: drawn on the bridge-side backplane rail (counted by pBp).
  connect(iSwLossDab.p, pBp.nc);
  connect(iSwLossDab.n, Vbp_src.n);
  connect(iSwLossDabCmd.y, iSwLossDab.i);
  // Inverter side: drawn on the DC link rail (sourced via DAB → counted by pBp).
  connect(iSwLossInv.p, RClink.n);
  connect(iSwLossInv.n, Clink.n);
  connect(iSwLossInvCmd.y, iSwLossInv.i);

  // ---------- Power accounting ----------
  connect(pBp.power, pBpAvg.u);

  // ---------- DAB outer loop ----------
  connect(VlinkRef.y, piVlink.u_s);
  connect(vLinkSense.v, vLinkFilt.u);
  connect(vLinkFilt.y, piVlink.u_m);
  connect(dabFF.y,   dabSum.u1);
  connect(piVlink.y, dabSum.u2);
  connect(dabSum.y,  dCmd.u);
  connect(one.y, phiAccDab.u);

  // ---------- DAB gate distribution ----------
  connect(gpA.y, gpA_inv.u);
  connect(gsC.y, gsC_inv.u);
  connect(gpA.y, SpAt.control);
  connect(gpA.y, SpBb.control);
  connect(gpA_inv.y, SpAb.control);
  connect(gpA_inv.y, SpBt.control);
  connect(gsC.y, SsCt.control);
  connect(gsC.y, SsDb.control);
  connect(gsC_inv.y, SsCb.control);
  connect(gsC_inv.y, SsDt.control);

  // ---------- Inverter current control ----------
  //connect(iRef.y, piI.u_s); oldpi
  //connect(iGridSense.i, piI.u_m);
  connect(mFF.y, mTotal.u1);
  connect(mPRsig.y, mTotal.u2);
  connect(mTotal.y, mSat.u);
  connect(mSat.y, cmp.u1);
  connect(saw.y, cmp.u2);

  // ---------- Inverter gates ----------
  connect(gateSiAt.y, SiAt.control);
  connect(gateSiAb.y, SiAb.control);
  connect(gateSiBt.y, SiBt.control);
  connect(gateSiBb.y, SiBb.control);

  connect(Vg.n, gndAC.p);

  // ---------- SOGI-PLL ----------
  der(vAlpha) = k_sogi*omega_nom*(vGridSense.v - vAlpha) - omegaPLL*vBeta;
  der(vBeta)  = omega_nom*vAlpha;
  vd = vAlpha*sin(theta) - vBeta*cos(theta);
  vq = vAlpha*cos(theta) + vBeta*sin(theta);
  der(vqInt) = vq;
  omegaPLL = omega_nom + k_pll*vq + (k_pll/Ti_pll)*vqInt;
  der(theta) = omegaPLL;

end FullStackPortLossy;