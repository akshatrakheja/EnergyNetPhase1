model LlcClosedLoop
  parameter Real Vin_val   = 400      "PV string DC bus (V)";
  parameter Real Vref_val  = 45       "target output voltage (V)";
  parameter Real f_min     = 80000    "min sw freq (Hz)";
  parameter Real f_max     = 200000   "max sw freq (Hz)";
  parameter Real Lr_val    = 40e-6;
  parameter Real Cr_val    = 63e-9;
  parameter Real Lm_val    = 200e-6;
  parameter Real n_val     = 4;
  parameter Real Co_val    = 100e-6;
  parameter Real Rload_val = 5;

  // Power stage (same as open-loop)
  Modelica.Electrical.Analog.Sources.ConstantVoltage Vin(V=Vin_val);
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch QH;
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch QL;
  Modelica.Electrical.Analog.Basic.Inductor Lr(L=Lr_val, i(start=0, fixed=true));
  Modelica.Electrical.Analog.Basic.Capacitor Cr(C=Cr_val, v(start=0, fixed=true));
  Modelica.Electrical.Analog.Basic.Inductor Lm(L=Lm_val, i(start=0, fixed=true));
  Modelica.Electrical.Analog.Ideal.IdealTransformer T1(n=n_val);
  Modelica.Electrical.Analog.Ideal.IdealDiode D1;
  Modelica.Electrical.Analog.Ideal.IdealDiode D2;
  Modelica.Electrical.Analog.Ideal.IdealDiode D3;
  Modelica.Electrical.Analog.Ideal.IdealDiode D4;
  Modelica.Electrical.Analog.Basic.Capacitor Co(C=Co_val, v(start=0, fixed=true));
  Modelica.Electrical.Analog.Basic.Resistor Rload(R=Rload_val);
  Modelica.Electrical.Analog.Basic.Ground gnd_pri;
  Modelica.Electrical.Analog.Basic.Ground gnd_sec;
  Modelica.Electrical.Analog.Sensors.VoltageSensor voSense;

  // Control loop
  Modelica.Blocks.Sources.Constant Vref(k=Vref_val);
  Modelica.Blocks.Continuous.FirstOrder vFilt(T=1e-4, y_start=0);
  Modelica.Blocks.Continuous.LimPID pi(
    controllerType=Modelica.Blocks.Types.SimpleController.PI,
    k=0.05, Ti=2e-4, yMax=1, yMin=0, y_start=0);
  // Variable-frequency oscillator: pi.y in [0,1] maps linearly to f in [f_max, f_min]
  Modelica.Blocks.Sources.Constant fMax(k=f_max);
  Modelica.Blocks.Math.Add freqMap(k1=1, k2=-(f_max - f_min));
  Modelica.Blocks.Continuous.Integrator phaseAcc(k=1, y_start=0);
  Modelica.Blocks.Sources.BooleanExpression pwmH(y = mod(phaseAcc.y, 1.0) < 0.5);
  Modelica.Blocks.Logical.Not invQH;

equation
  // Half-bridge primary
  connect(Vin.p, QH.p);
  connect(QH.n, QL.p);
  connect(QL.n, Vin.n);
  connect(Vin.n, gnd_pri.p);

  // Resonant tank + transformer
  connect(QH.n, Lr.p);
  connect(Lr.n, Cr.p);
  connect(Cr.n, T1.p1);
  connect(Lm.p, T1.p1);
  connect(Lm.n, T1.n1);
  connect(T1.n1, gnd_pri.p);

  // Secondary full-bridge rectifier
  connect(T1.p2, D1.p);
  connect(D1.n, Co.p);
  connect(T1.n2, D3.p);
  connect(D3.n, Co.p);
  connect(gnd_sec.p, D2.p);
  connect(D2.n, T1.p2);
  connect(gnd_sec.p, D4.p);
  connect(D4.n, T1.n2);

  // Output cap + load + sensor
  connect(Co.n, gnd_sec.p);
  connect(Co.p, Rload.p);
  connect(Rload.n, gnd_sec.p);
  connect(voSense.p, Co.p);
  connect(voSense.n, gnd_sec.p);

  // Control wiring
  connect(voSense.v, vFilt.u);
  connect(vFilt.y, pi.u_m);
  connect(Vref.y, pi.u_s);
  connect(fMax.y, freqMap.u1);
  connect(pi.y, freqMap.u2);
  connect(freqMap.y, phaseAcc.u);

  // PWM out (complementary)
  connect(pwmH.y, QH.control);
  connect(pwmH.y, invQH.u);
  connect(invQH.y, QL.control);
end LlcClosedLoop;