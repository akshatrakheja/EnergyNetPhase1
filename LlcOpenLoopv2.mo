model LlcOpenLoopv2
  parameter Real Vin_val   = 400      "PV string DC bus (V)";
  parameter Real T_sw      = 10e-6    "switching period (s) -> 100 kHz";
  parameter Real Lr_val    = 40e-6    "resonant inductor (H)";
  parameter Real Cr_val    = 63e-9    "resonant capacitor (F)";
  parameter Real Lm_val    = 200e-6   "magnetizing inductance (H)";
  parameter Real n_val     = 4        "turns ratio Np:Ns";
  parameter Real Co_val    = 100e-6   "output cap (F)";
  parameter Real Rload_val = 5        "load (ohm)";

  Modelica.Electrical.Analog.Sources.ConstantVoltage Vin(V=Vin_val)
    annotation(Placement(transformation(origin={-90,40}, extent={{-10,-10},{10,10}}, rotation=270)));
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch QH
    annotation(Placement(transformation(origin={-60,60}, extent={{-10,-10},{10,10}}, rotation=270)));
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch QL
    annotation(Placement(transformation(origin={-60,20}, extent={{-10,-10},{10,10}}, rotation=270)));
  Modelica.Electrical.Analog.Basic.Inductor Lr(L=Lr_val, i(start=0, fixed=true))
    annotation(Placement(transformation(origin={-30,50}, extent={{-10,-10},{10,10}})));
  Modelica.Electrical.Analog.Basic.Capacitor Cr(C=Cr_val, v(start=0, fixed=true))
    annotation(Placement(transformation(origin={-10,50}, extent={{-10,-10},{10,10}})));
  Modelica.Electrical.Analog.Basic.Inductor Lm(L=Lm_val, i(start=0, fixed=true))
    annotation(Placement(transformation(origin={20,40}, extent={{-10,-10},{10,10}}, rotation=270)));
  Modelica.Electrical.Analog.Ideal.IdealTransformer T1(n=n_val)
    annotation(Placement(transformation(origin={40,40}, extent={{-10,-10},{10,10}})));
  Modelica.Electrical.Analog.Ideal.IdealDiode D1
    annotation(Placement(transformation(origin={70,60}, extent={{-10,-10},{10,10}}, rotation=90)));
  Modelica.Electrical.Analog.Ideal.IdealDiode D3
    annotation(Placement(transformation(origin={70,20}, extent={{-10,-10},{10,10}}, rotation=90)));
  Modelica.Electrical.Analog.Ideal.IdealDiode D2
    annotation(Placement(transformation(origin={85,60}, extent={{-10,-10},{10,10}}, rotation=90)));
  Modelica.Electrical.Analog.Ideal.IdealDiode D4
    annotation(Placement(transformation(origin={85,20}, extent={{-10,-10},{10,10}}, rotation=90)));
  Modelica.Electrical.Analog.Basic.Capacitor Co(C=Co_val, v(start=0, fixed=true))
    annotation(Placement(transformation(origin={105,40}, extent={{-10,-10},{10,10}}, rotation=270)));
  Modelica.Electrical.Analog.Basic.Resistor Rload(R=Rload_val)
    annotation(Placement(transformation(origin={125,40}, extent={{-10,-10},{10,10}}, rotation=270)));
  Modelica.Electrical.Analog.Basic.Ground gnd_pri
    annotation(Placement(transformation(origin={14,-40}, extent={{-10,-10},{10,10}})));
  Modelica.Electrical.Analog.Basic.Ground gnd_sec
    annotation(Placement(transformation(origin={105,-10}, extent={{-10,-10},{10,10}})));
  Modelica.Electrical.Analog.Sensors.VoltageSensor voSense
    annotation(Placement(transformation(origin={145,40}, extent={{-10,-10},{10,10}}, rotation=270)));
  Modelica.Blocks.Sources.BooleanPulse pwmH(period=T_sw, width=50)
    annotation(Placement(transformation(origin={-90,80}, extent={{-10,-10},{10,10}})));
  Modelica.Blocks.Logical.Not invQH
    annotation(Placement(transformation(origin={-60,80}, extent={{-10,-10},{10,10}})));
equation
  // Half-bridge primary
  connect(Vin.p, QH.p);
  connect(QH.n, QL.p);
  connect(QL.n, Vin.n);
  connect(Vin.n, gnd_pri.p);
  // Resonant tank
  connect(QH.n, Lr.p);
  connect(Lr.n, Cr.p);
  connect(Cr.n, T1.p1);
  // Magnetizing inductance in parallel with primary
  connect(T1.p1, Lm.p);
  connect(Lm.n, T1.n1);
  // Primary return
  connect(T1.n1, gnd_pri.p);
  // Secondary full-bridge rectifier
  connect(T1.p2, D1.p);     connect(D1.n, Co.p);
  connect(T1.n2, D3.p);     connect(D3.n, Co.p);
  connect(gnd_sec.p, D2.p); connect(D2.n, T1.p2);
  connect(gnd_sec.p, D4.p); connect(D4.n, T1.n2);
  // Output filter + load
  connect(Co.n, gnd_sec.p);
  connect(Co.p, Rload.p);
  connect(Rload.n, gnd_sec.p);
  // Output sense
  connect(voSense.p, Co.p);
  connect(voSense.n, gnd_sec.p);
  // PWM control
  connect(pwmH.y, QH.control);
  connect(pwmH.y, invQH.u);
  connect(invQH.y, QL.control);
end LlcOpenLoopv2;