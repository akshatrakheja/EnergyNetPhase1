model FullStackPort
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

  // ===== Backplane & ground =====
  Modelica.Electrical.Analog.Sources.ConstantVoltage Vbp_src(V=Vbp);
  Modelica.Electrical.Analog.Basic.Ground gnd;
  Modelica.Electrical.Analog.Basic.Ground gndAC;

  // ===== DAB primary bridge =====
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SpAt;
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SpAb;
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SpBt;
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SpBb;
  Modelica.Electrical.Analog.Basic.Inductor Ldab(L=L_dab, i(start=0, fixed=true));
  Modelica.Electrical.Analog.Ideal.IdealTransformer T1(n=n_xfm);

  // ===== DAB secondary bridge =====
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SsCt;
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SsCb;
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SsDt;
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SsDb;

  // ===== DC link =====
  Modelica.Electrical.Analog.Basic.Capacitor Clink(C=Clink_val, v(start=Vlink_ref, fixed=true));
  Modelica.Electrical.Analog.Sensors.VoltageSensor vLinkSense;

  // ===== Inverter bridge =====
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SiAt;
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SiAb;
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SiBt;
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SiBb;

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
  Modelica.Blocks.Continuous.FirstOrder pAvg(T=5e-3, y_start=0);

  // ===== Dispatch ramp =====
  Modelica.Blocks.Sources.Ramp Pref(
    height=Pref_val, duration=t_pref_ramp, offset=0, startTime=t_inv_enable);
  Modelica.Blocks.Sources.RealExpression IpkRefSig(y = Pref.y*sqrt(2)/Vg_rms);

  // ===== DAB outer loop: PI on Vlink → phase shift =====
  Modelica.Blocks.Sources.Constant VlinkRef(k=Vlink_ref);
  Modelica.Blocks.Continuous.LimPID piVlink(
    controllerType=Modelica.Blocks.Types.SimpleController.PI,
    k=0.01, Ti=5e-3, yMax=0.25, yMin=-0.25, y_start=0);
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
  Modelica.Blocks.Continuous.LimPID piI(
    controllerType=Modelica.Blocks.Types.SimpleController.PI,
    k=5e-4, Ti=2e-3, yMax=0.3, yMin=-0.3, y_start=0);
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

  // ===== PLL state =====
  Real vAlpha(start=0, fixed=true);
  Real vBeta(start=0, fixed=true);
  Real theta(start=0, fixed=true);
  Real omegaPLL;
  Real vd;
  Real vq;
  Real vqInt(start=0, fixed=true);

equation
  // ---------- DAB primary bridge ----------
  connect(Vbp_src.p, SpAt.p);
  connect(SpAt.n, SpAb.p);
  connect(SpAb.n, Vbp_src.n);
  connect(Vbp_src.p, SpBt.p);
  connect(SpBt.n, SpBb.p);
  connect(SpBb.n, Vbp_src.n);
  connect(Vbp_src.n, gnd.p);

  // ---------- DAB inductor + transformer ----------
  connect(SpAt.n, Ldab.p);
  connect(Ldab.n, T1.p1);
  connect(SpBt.n, T1.n1);

  // ---------- DAB secondary bridge across DC link ----------
  connect(Clink.p, SsCt.p);
  connect(SsCt.n, SsCb.p);
  connect(SsCb.n, Clink.n);
  connect(Clink.p, SsDt.p);
  connect(SsDt.n, SsDb.p);
  connect(SsDb.n, Clink.n);
  connect(T1.p2, SsCt.n);
  connect(T1.n2, SsDt.n);

  // ---------- Link sensor ----------
  connect(vLinkSense.p, Clink.p);
  connect(vLinkSense.n, Clink.n);

  // ---------- Inverter bridge across DC link ----------
  connect(Clink.p, SiAt.p);
  connect(SiAt.n, SiAb.p);
  connect(SiAb.n, Clink.n);
  connect(Clink.p, SiBt.p);
  connect(SiBt.n, SiBb.p);
  connect(SiBb.n, Clink.n);

  // ---------- LCL + grid path ----------
  connect(SiAt.n, L1.p);
  connect(L1.n, L2.p);
  connect(L1.n, Rd.p);
  connect(Rd.n, Cf.p);
  connect(Cf.n, SiBt.n);
  connect(L2.n, iGridSense.p);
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

  // ---------- DAB outer loop ----------
  connect(VlinkRef.y, piVlink.u_s);
  connect(vLinkSense.v, piVlink.u_m);
  connect(piVlink.y, dCmd.u);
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
  connect(iRef.y, piI.u_s);
  connect(iGridSense.i, piI.u_m);
  connect(mFF.y, mTotal.u1);
  connect(piI.y, mTotal.u2);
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

end FullStackPort;