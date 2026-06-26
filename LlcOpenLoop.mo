model LlcOpenLoop
  parameter Real Vin_val   = 400      "PV string DC bus (V)";
  parameter Real T_sw      = 10e-6    "switching period (s) -> 100 kHz";
  parameter Real Lr_val    = 40e-6    "resonant inductor (H)";
  parameter Real Cr_val    = 63e-9    "resonant capacitor (F)";
  parameter Real Lm_val    = 200e-6   "magnetizing inductance (H)";
  parameter Real n_val     = 4        "turns ratio Np:Ns";
  parameter Real Co_val    = 100e-6   "output cap (F)";
  parameter Real Rload_val = 5        "load (ohm)";

  Modelica.Electrical.Analog.Sources.ConstantVoltage Vin(V=Vin_val)
    annotation(Placement(transformation(origin = {-94, -30},extent={{-100,30},{-80,50}}, rotation= 270)));
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch QH
    annotation(Placement(transformation(origin = {-166, 0},extent={{-70,60},{-50,80}}, rotation=270)));
  Modelica.Electrical.Analog.Ideal.IdealClosingSwitch QL
    annotation(Placement(transformation(origin = {-128, -44},extent={{-70,20},{-50,40}}, rotation=270)));
  Modelica.Electrical.Analog.Basic.Inductor Lr(L=Lr_val, i(start=0, fixed=true))
    annotation(Placement(transformation(origin = {-206, 10}, extent = {{-40, 70}, {-20, 90}}, rotation = -90)));
  Modelica.Electrical.Analog.Basic.Capacitor Cr(C=Cr_val, v(start=0, fixed=true))
    annotation(Placement(transformation(origin = {-114, -94}, extent = {{-10, 70}, {10, 90}})));
  Modelica.Electrical.Analog.Basic.Inductor Lm(L=Lm_val, i(start=0, fixed=true))
    annotation(Placement(transformation(origin = {-148, -26},extent={{20,30},{40,50}}, rotation = -90)));
  Modelica.Electrical.Analog.Ideal.IdealTransformer T1(n=n_val)
    annotation(Placement(transformation(origin = {-60, -116}, extent = {{40, 50}, {60, 70}})));
  Modelica.Electrical.Analog.Ideal.IdealDiode D1
    annotation(Placement(transformation(origin = {-66, 44},extent={{70,70},{90,90}}, rotation=270)));
  Modelica.Electrical.Analog.Ideal.IdealDiode D3
    annotation(Placement(transformation(origin = {-2, 44},extent={{70,40},{90,60}}, rotation=270)));
  Modelica.Electrical.Analog.Ideal.IdealDiode D2
    annotation(Placement(transformation(origin = {-48, 74},extent={{100,70},{120,90}}, rotation=270)));
  Modelica.Electrical.Analog.Ideal.IdealDiode D4
    annotation(Placement(transformation(origin = {14, 74},extent={{100,40},{120,60}}, rotation=270)));
  Modelica.Electrical.Analog.Basic.Capacitor Co(C=Co_val, v(start=0, fixed=true))
    annotation(Placement(transformation(origin = {70, 170},extent={{130,40},{150,60}}, rotation=270)));
  Modelica.Electrical.Analog.Basic.Resistor Rload(R=Rload_val)
    annotation(Placement(transformation(origin = {-54, -118},extent={{160,40},{180,60}})));
  Modelica.Electrical.Analog.Basic.Ground gnd_pri
    annotation(Placement(transformation(origin = {56, 16}, extent = {{-100, -10}, {-80, 10}})));
  Modelica.Electrical.Analog.Basic.Ground gnd_sec
    annotation(Placement(transformation(origin = {-80, -88}, extent = {{130, 0}, {150, 20}})));
  Modelica.Electrical.Analog.Sensors.VoltageSensor voSense
    annotation(Placement(transformation(origin = {104, 166},extent={{190,40},{210,60}}, rotation = -90)));
  Modelica.Blocks.Sources.BooleanPulse pwmH(period=T_sw, width=50)
    annotation(Placement(transformation(origin = {41, -37}, extent = {{-195, 135}, {-165, 165}})));
  Modelica.Blocks.Logical.Not invQH
    annotation(Placement(transformation(origin = {-112, 10}, extent = {{-100, 90}, {-80, 110}}, rotation = -90)));
equation
  connect(Vin.p, QH.p) annotation(
    Line(points = {{-54, 70}, {-96, 70}}, color = {0, 0, 255}));
  connect(QH.n, QL.p) annotation(
    Line(points = {{-96, 50}, {-96.5, 50}, {-96.5, 48}, {-95, 48}, {-95, 44}, {-96, 44}, {-96, 36}, {-98, 36}, {-98, 26}}, color = {0, 0, 255}));
  connect(QL.n, Vin.n) annotation(
    Line(points = {{-98, 6}, {-54, 6}, {-54, 50}}, color = {0, 0, 255}));
  connect(Vin.n, gnd_pri.p) annotation(
    Line(points = {{-54, 50}, {-34, 50}, {-34, 26}}, color = {0, 0, 255}));
  connect(QH.n, Lr.p) annotation(
    Line(points = {{-126, 50}, {-96, 50}}, color = {0, 0, 255}));
  connect(Lr.n, Cr.p) annotation(
    Line(points = {{-126, 30}, {-124, 30}, {-124, -14}}, color = {0, 0, 255}));
  connect(Cr.n, T1.p1) annotation(
    Line(points = {{-104, -14}, {-63, -14}, {-63, -46}, {-20, -46}}, color = {0, 0, 255}));
  connect(Lm.n, T1.n1) annotation(
    Line(points = {{-108, -66}, {-20, -66}}, color = {0, 0, 255}));
  connect(T1.n1, gnd_pri.p) annotation(
    Line(points = {{-20, -66}, {-20, -31}, {-34, -31}, {-34, 26}}, color = {0, 0, 255}));
  connect(T1.p2, D1.p) annotation(
    Line(points = {{0, -46}, {0, -26}, {14, -26}}, color = {0, 0, 255}));    connect(D1.n, Co.p) annotation(
    Line(points = {{14, -46}, {55, -46}, {55, 40}, {120, 40}}, color = {0, 0, 255}));
  connect(T1.n2, D3.p);    connect(D3.n, Co.p) annotation(
    Line(points = {{48, -46}, {79, -46}, {79, 40}, {120, 40}}, color = {0, 0, 255}));
  connect(D2.p, gnd_sec.p);  connect(D2.n, T1.p2);
  connect(D4.p, gnd_sec.p);  connect(D4.n, T1.n2);
  connect(Co.n, gnd_sec.p) annotation(
    Line(points = {{120, 20}, {60, 20}, {60, -68}}, color = {0, 0, 255}));
  connect(Co.p, Rload.p) annotation(
    Line(points = {{120, 40}, {120, -13}, {106, -13}, {106, -68}}, color = {0, 0, 255}));
  connect(Rload.n, gnd_sec.p) annotation(
    Line(points = {{126, -68}, {60, -68}}, color = {0, 0, 255}));
  connect(voSense.p, Co.p) annotation(
    Line(points = {{120, 40}, {120, -24}, {154, -24}}, color = {0, 0, 255}));
  connect(voSense.n, gnd_sec.p) annotation(
    Line(points = {{154, -44}, {76, -44}, {76, -52}, {60, -52}, {60, -68}}, color = {0, 0, 255}));
  connect(pwmH.y, QH.control) annotation(
    Line(points = {{-122.5, 113}, {-122.5, 81}, {-84, 81}, {-84, 60}}, color = {255, 0, 255}));
  connect(invQH.y, QL.control) annotation(
    Line(points = {{-12, 89}, {-86, 89}, {-86, 16}}, color = {255, 0, 255}));
  connect(Vin.p, QH.p) annotation(
    Line(points = {{4, 28}, {-38, 28}}, color = {0, 0, 255}));
  connect(QH.n, QL.p) annotation(
    Line(points = {{-38, 8}, {-40, 8}, {-40, -16}}, color = {0, 0, 255}));
  connect(QL.n, Vin.n) annotation(
    Line(points = {{-40, -36}, {4, -36}, {4, 8}}, color = {0, 0, 255}));
  connect(Vin.n, gnd_pri.p) annotation(
    Line(points = {{4, 8}, {20, 8}, {20, 0}}, color = {0, 0, 255}));
  connect(Lr.p, QH.n) annotation(
    Line(points = {{-68, 8}, {-38, 8}}, color = {0, 0, 255}));
  connect(Lr.n, Cr.p) annotation(
    Line(points = {{-68, -12}, {-66, -12}, {-66, -56}}, color = {0, 0, 255}));
  connect(Cr.n, T1.p1) annotation(
    Line(points = {{-46, -56}, {-22, -56}}, color = {0, 0, 255}));
  connect(Lm.p, T1.p1) annotation(
    Line(points = {{-108, -46}, {-20, -46}}, color = {0, 0, 255}));
  connect(Lm.n, T1.n1) annotation(
    Line(points = {{-50, -100}, {-22, -100}}, color = {0, 0, 255}));
  connect(T1.n1, gnd_pri.p) annotation(
    Line(points = {{12, -100}, {12, -50}}, color = {0, 0, 255}));
  connect(T1.p2, D1.p) annotation(
    Line(points = {{56, -52}, {88, -52}}, color = {0, 0, 255}));
  connect(D1.n, Co.p) annotation(
    Line(points = {{88, -72}, {122, -72}}, color = {0, 0, 255}));
  connect(T1.p2, D2.p) annotation(
    Line(points = {{0, -46}, {17, -46}, {17, -26}, {32, -26}}, color = {0, 0, 255}));
  connect(T1.p2, D3.p) annotation(
    Line(points = {{0, -46}, {25, -46}, {25, -26}, {48, -26}}, color = {0, 0, 255}));
  connect(T1.p2, D4.p) annotation(
    Line(points = {{0, -46}, {33, -46}, {33, -26}, {64, -26}}, color = {0, 0, 255}));
  connect(D2.n, Co.p) annotation(
    Line(points = {{32, -46}, {64, -46}, {64, 40}, {120, 40}}, color = {0, 0, 255}));
  connect(D3.n, Co.p) annotation(
    Line(points = {{110, -72}, {150, -72}}, color = {0, 0, 255}));
  connect(D4.n, Co.p) annotation(
    Line(points = {{64, -46}, {88, -46}, {88, 40}, {120, 40}}, color = {0, 0, 255}));
  connect(Co.p, Rload.p) annotation(
    Line(points = {{92, -30}, {116, -30}, {116, -2}}, color = {0, 0, 255}));
  connect(Co.p, voSense.p) annotation(
    Line(points = {{92, -30}, {92, 34}}, color = {0, 0, 255}));
  connect(Co.n, gnd_sec.p) annotation(
    Line(points = {{92, -50}, {60, -50}, {60, -68}}, color = {0, 0, 255}));
  connect(Rload.n, gnd_sec.p) annotation(
    Line(points = {{136, -2}, {60, -2}, {60, -68}}, color = {0, 0, 255}));
  connect(voSense.n, gnd_sec.p) annotation(
    Line(points = {{112, 34}, {60, 34}, {60, -68}}, color = {0, 0, 255}));
  connect(pwmH.y, QH.control) annotation(
    Line(points = {{-84, 102}, {-84, 60}}, color = {255, 0, 255}));
  connect(invQH.y, QL.control) annotation(
    Line(points = {{-42, 108}, {-86, 108}, {-86, 16}}, color = {255, 0, 255}));
  connect(pwmH.y, invQH.u) annotation(
    Line(points = {{-122.5, 113}, {-122.5, 112}, {-12, 112}}, color = {255, 0, 255}));
end LlcOpenLoop;