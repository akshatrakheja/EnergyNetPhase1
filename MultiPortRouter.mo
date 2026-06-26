model MultiPortRouter
  "Stage 6: three ports cooperating on a shared 400 V DC backplane via EROS-lite droop"

  // ===================== Parameters =====================
  parameter Modelica.Units.SI.Voltage     Vbp_nom  = 400;
  parameter Modelica.Units.SI.Capacitance Cbp_val  = 5e-3;

  // Inner-loop time constants (from Stages 3 / 4b / 5d)
  parameter Modelica.Units.SI.Time tau_solar = 2e-3;
  parameter Modelica.Units.SI.Time tau_bat   = 1e-3;
  parameter Modelica.Units.SI.Time tau_grid  = 5e-3;
  parameter Modelica.Units.SI.Time tau_load  = 1e-3;

  // EROS-lite droop slopes (W per V of bus error).
  // Battery steepest -> primary swing. Grid gentlest -> last resort.
  parameter Real k_droop_bat  = 500;
  parameter Real k_droop_grid = 100;

  // Port saturation (rough ratings, W)
  parameter Real P_bat_max  = 5000;
  parameter Real P_grid_max = 5000;

  // Scenario
  parameter Modelica.Units.SI.Time  t_solar_on   = 0.1;
  parameter Modelica.Units.SI.Power P_solar_max  = 0;
  parameter Modelica.Units.SI.Time  t_load_on    = 0.1;
  parameter Modelica.Units.SI.Power P_load       = 3000;

  // ===================== Backplane node =====================
  Modelica.Electrical.Analog.Basic.Capacitor Cbp(C = Cbp_val,
                                                 v(start = Vbp_nom, fixed = true));
  Modelica.Electrical.Analog.Basic.Ground gnd;
  Modelica.Electrical.Analog.Sensors.VoltageSensor vBp;

  // ===================== Ports (controlled current sources) =====================
  // Orientation: n -> bp+, p -> gnd, so positive i  =  inject INTO bus.
  Modelica.Electrical.Analog.Sources.SignalCurrent iSolar;
  Modelica.Electrical.Analog.Sources.SignalCurrent iBat;
  Modelica.Electrical.Analog.Sources.SignalCurrent iGrid;
  // Load is a sink: p -> bp+, n -> gnd, positive i  =  DRAIN from bus.
  Modelica.Electrical.Analog.Sources.SignalCurrent iLoadSink;

  // ===================== Inner-loop lags =====================
  Modelica.Blocks.Continuous.FirstOrder solarDyn(T = tau_solar, y_start = 0);
  Modelica.Blocks.Continuous.FirstOrder batDyn  (T = tau_bat,   y_start = 0);
  Modelica.Blocks.Continuous.FirstOrder gridDyn (T = tau_grid,  y_start = 0);
  Modelica.Blocks.Continuous.FirstOrder loadDyn (T = tau_load,  y_start = 0);

  // ===================== Scenario setpoints =====================
  Modelica.Blocks.Sources.Ramp solarRamp(height = P_solar_max, duration = 0.02,
                                          startTime = t_solar_on, offset = 0);
  Modelica.Blocks.Sources.Step loadStep (height = P_load,        startTime = t_load_on);

  // ===================== EROS-lite droop scheduler =====================
  // P_port = -k_droop * (vBp - Vbp_nom)
  //   bus high -> port absorbs (negative command on the source -> drains)
  //   bus low  -> port injects
  Modelica.Blocks.Sources.Constant vBpRef(k = Vbp_nom);
  Modelica.Blocks.Math.Add  vErr(k1 = +1, k2 = -1);                      // vBp.v - Vbp_nom

  Modelica.Blocks.Math.Gain         batDroop (k = -k_droop_bat);
  Modelica.Blocks.Nonlinear.Limiter batClamp (uMax = P_bat_max,  uMin = -P_bat_max);

  Modelica.Blocks.Math.Gain         gridDroop(k = -k_droop_grid);
  Modelica.Blocks.Nonlinear.Limiter gridClamp(uMax = P_grid_max, uMin = -P_grid_max);

  // ===================== Power -> current =====================
  // i = P / vBp, with a 50 V floor to avoid div-by-zero on cold start
  Modelica.Blocks.Sources.RealExpression iSolarCmd(y = solarDyn.y / max(vBp.v, 50));
  Modelica.Blocks.Sources.RealExpression iBatCmd  (y = batDyn.y   / max(vBp.v, 50));
  Modelica.Blocks.Sources.RealExpression iGridCmd (y = gridDyn.y  / max(vBp.v, 50));
  Modelica.Blocks.Sources.RealExpression iLoadCmd (y = loadDyn.y  / max(vBp.v, 50));

equation
  // --- Backplane ---
  connect(Cbp.n, gnd.p);
  connect(vBp.p, Cbp.p);
  connect(vBp.n, Cbp.n);

  // --- Ports onto the bus ---
  connect(iSolar.n, Cbp.p);    connect(iSolar.p, Cbp.n);
  connect(iBat.n,   Cbp.p);    connect(iBat.p,   Cbp.n);
  connect(iGrid.n,  Cbp.p);    connect(iGrid.p,  Cbp.n);
  connect(iLoadSink.p, Cbp.p); connect(iLoadSink.n, Cbp.n);

  // --- Bus error ---
  connect(vBp.v,    vErr.u1);
  connect(vBpRef.y, vErr.u2);

  // --- Droop dispatch ---
  connect(vErr.y, batDroop.u);
  connect(batDroop.y, batClamp.u);
  connect(batClamp.y, batDyn.u);

  connect(vErr.y, gridDroop.u);
  connect(gridDroop.y, gridClamp.u);
  connect(gridClamp.y, gridDyn.u);

  // --- Non-dispatchable: solar and load follow their external schedules ---
  connect(solarRamp.y, solarDyn.u);
  connect(loadStep.y,  loadDyn.u);

  // --- Drive the controlled current sources ---
  connect(iSolarCmd.y, iSolar.i);
  connect(iBatCmd.y,   iBat.i);
  connect(iGridCmd.y,  iGrid.i);
  connect(iLoadCmd.y,  iLoadSink.i);

  annotation(experiment(StopTime = 0.5, Interval = 1e-4));
end MultiPortRouter;