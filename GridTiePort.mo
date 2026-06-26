model GridTiePort
  // ===== Market-selectable parameters (defaults: Indian grid, 3 kW export) =====
  parameter Real Vdc_val  = 400   "DC link (V) — set by upstream DAB";
  parameter Real Vg_rms   = 230   "Grid RMS — India/UK: 230, US split: 240, US: 120";
  parameter Real fg       = 50    "Grid frequency — India/UK: 50, US: 60";
  parameter Real Pref_val = 3000  "Active power setpoint (W); +ve = export";
  parameter Real Linv_val = 2e-3  "Inverter-side L filter (H)";
  parameter Real fsw      = 10e3  "PWM frequency (Hz)";
  // Derived
  parameter Real Vg_peak  = Vg_rms * sqrt(2);
  parameter Real omega    = 2 * Modelica.Constants.pi * fg;
  parameter Real Ipk_ref  = Pref_val * sqrt(2) / Vg_rms;

  // ===== Power stage =====
  Modelica.Electrical.Analog.Sources.ConstantVoltage Vdc(V=Vdc_val);
  Modelica.Electrical.Analog.Basic.Ground gnd;

  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SAt;
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SAb;
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SBt;
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch SBb;

  Modelica.Electrical.Analog.Basic.Inductor Linv(L=Linv_val, i(start=0, fixed=true));
  Modelica.Electrical.Analog.Sources.SignalVoltage Vg;
  Modelica.Blocks.Sources.RealExpression VgCmd(
    y = Vg_peak * (1 + 0.10*(if time < 0.05 then 0
                             elseif time < 0.10 then -1
                             else 0))
         * sin(omega*time));
  Modelica.Electrical.Analog.Sensors.CurrentSensor iGrid;
  Modelica.Electrical.Analog.Sensors.PowerSensor pGrid;
  Modelica.Blocks.Sources.RealExpression pRaw(y=pGrid.power);
  Modelica.Blocks.Continuous.FirstOrder pAvg(T=5e-3, y_start=0);

  // ===== Control =====
  // Reference current: sine in-phase with grid (unity PF)
  Modelica.Blocks.Sources.RealExpression iRef(
    y = Ipk_ref * sin(omega*time));

  // Feedforward modulation: m_ff = (v_grid + L·di_ref/dt) / V_dc
  Modelica.Blocks.Sources.RealExpression mFF(
    y = (Vg_peak*sin(omega*time)
         + Linv_val*Ipk_ref*omega*cos(omega*time)) / Vdc_val);

  // PI cleanup on current error
  Modelica.Blocks.Continuous.LimPID piI(
    controllerType=Modelica.Blocks.Types.SimpleController.PI,
    k=5e-4, Ti=2e-3,
    yMax=0.3, yMin=-0.3,
    y_start=0);

  Modelica.Blocks.Math.Add mTotal(k1=1, k2=1);
  Modelica.Blocks.Nonlinear.Limiter mSat(uMax=1, uMin=-1);

  // Sawtooth carrier at fsw
  Modelica.Blocks.Sources.SawTooth saw(amplitude=2, period=1/fsw, offset=-1);

  Modelica.Blocks.Logical.Greater cmp;
  Modelica.Blocks.Logical.Not invG;

equation
  // ----- H-bridge -----
  connect(Vdc.p, SAt.p);
  connect(SAt.n, SAb.p);
  connect(SAb.n, Vdc.n);
  connect(Vdc.p, SBt.p);
  connect(SBt.n, SBb.p);
  connect(SBb.n, Vdc.n);
  connect(Vdc.n, gnd.p);

  // ----- Output filter & grid -----
  connect(SAt.n, Linv.p);          // bridge midpoint A → L
  connect(Linv.n, iGrid.p);
  connect(iGrid.n, pGrid.pc);
  connect(pGrid.nc, Vg.p);
  connect(Vg.n, SBt.n);            // grid neutral → bridge midpoint B

  // PowerSensor voltage taps across the grid source
  connect(pGrid.pv, Vg.p);
  connect(pGrid.nv, Vg.n);

  // Power averaging for monitoring
  connect(pRaw.y, pAvg.u);

  // ----- Current control -----
  connect(iRef.y, piI.u_s);
  connect(iGrid.i, piI.u_m);

  // FF + PI → modulation
  connect(mFF.y, mTotal.u1);
  connect(piI.y, mTotal.u2);
  connect(mTotal.y, mSat.u);

  // ----- PWM modulator -----
  connect(mSat.y, cmp.u1);
  connect(saw.y, cmp.u2);

  // ----- Gate distribution (bipolar PWM) -----
  connect(cmp.y, invG.u);
  connect(cmp.y,  SAt.control);
  connect(cmp.y,  SBb.control);
  connect(invG.y, SAb.control);
  connect(invG.y, SBt.control);
  
  connect(VgCmd.y, Vg.v);
end GridTiePort;