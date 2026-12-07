function p = INDI_DATCOM_RascalParams()
% This function defines all the constants to be used when simulating the
% Rascal aircraft with the aerodynamics split into components: wing,
% horizontal tail, vertical tail, fuselage and the three control surfaces.
% Aircraft data: Rascal 110 Thesis by Jodeh (2006), Appendix H code, in SI.
% The whole-aircraft Datcom tables are NOT in this file any more. They are
% still in DATCOM_RascalParams.m.
% Body frame: x forward, y right, z down, origin at CG.
% JSBSim structural frame: x aft, y right, z up, origin at VRP (nose).

%% Unit conversions (the thesis code is in slug, ft, lbf)
ft   = 0.3048;                 % m
slug = 14.593903;              % kg

%% Environment
disp("Loading the Environment data....")
p.g = 9.80665;                 % m/s^2

%% Mass and Inertia (thesis Appendix H: empty aircraft, measured inertias)
disp("Loading the Mass data....")
p.MASS = 0.487669*slug;     % kg (7.117 kg, empty). The Datcom input deck has WT = 17 lb (7.711 kg)
Ixx = 1.9480*slug*ft^2; Iyy = 1.5523*slug*ft^2; Izz = 1.9166*slug*ft^2;   % kg*m^2 (2.6411, 2.1046, 2.5986)
Ixy = 0;      Ixz = 0;      Iyz = 0;
p.INERTIA_TENSOR  = [ Ixx -Ixy -Ixz;
                     -Ixy  Iyy -Iyz;
                     -Ixz -Iyz  Izz];
p.INERTIA_INVERSE = inv(p.INERTIA_TENSOR);

%% Geometry (thesis Appendix H)
disp("Loading the Geometry data....")
p.S = 10.56*ft^2;           % Wing area (m^2), 0.9811
p.b = 9.16*ft;              % Wingspan (m), 2.7920
p.c = 1.3333*ft;            % Reference chord (m), 0.4064: wing root chord, the length the thesis code uses for moments

% Structural frame -> body frame (about CG)
cg = [0.9246 0 0.1016];     % CG in structural frame (m)
s2b = @(r) [-(r(1)-cg(1)); r(2)-cg(2); -(r(3)-cg(3))];

p.R_AERO = [0; 0; 0];                   % Component moments are taken about the CG directly
p.R_PROP = s2b([0.0254 0 0]);           % Propeller (thrust point)

%% Landing Gear
disp("Loading the Landing Gear data....")
p.R_GEAR = [(s2b([0.8407 -0.3277 -0.3327]))'; ...   % Left main
            (s2b([0.8407  0.3277 -0.3327]))'; ...   % Right main
            (s2b([1.7501  0      -0.1016]))'];      % Tail wheel
p.GEAR_K = 7005.1;          % Spring coeff (N/m)
p.GEAR_C = 1459.4;          % Damping coeff (N*s/m)
p.MU_STATIC  = 0.8;
p.MU_DYNAMIC = 0.5;
p.MU_ROLLING = 0.1;
p.TAIL_MAX_STEER = deg2rad(30);

%% Contact points - these are crucial points we want to know the exact location of
 
p.CONTACT_POINTS = [(s2b([0.9246  0 0.2540]))'; ... % Wing 1/4th MAC Location (any side)
                    (s2b([2.0426  0 0.1516]))'; ... % Tail 1/4th MAC Location (any side)
                    (s2b([0.9246  1.3970 0.2921]))'; ... % Wing Tip Right
                    (s2b([0.9246 -1.3970 0.2921]))'; ... % Wing Tip Left
                    (s2b([2.0426 -0.4636 0.1516]))'; ... % Tail Horizontal Stabilizer Left tip
                    (s2b([2.0426  0.4636 0.1516]))'; ... % Tail Horizontal Stabilizer Right tip
                    (s2b([2.0426  0 0.4374]))'; ... % Tail Vertical Stabilizer Tip
                    (s2b([0.3786  0 -0.1270]))' ... % Propeller Tip (nose)
                    ];
p.CONTACT_COUNT = size(p.CONTACT_POINTS,1);
p.CONTACT_STIFFNESS = 70000;
p.CONTACT_DAMPING = 1500;
%% Control Surfaces (limits in rad)
disp("Loading the Control Surface data....")
p.DE_MIN = -0.35; 
p.DE_MAX = 0.30;      % Elevator

p.DA_MAX = 0.35;
p.DA_MIN = -0.35;      % Aileron

p.DR_MAX = 0.35;    
p.DR_MIN = -0.35;    % Rudder

%% Propulsion (JSBSim: Zenoah G-26A as 2207 W source + 18x8 prop)
disp("Loading the Propulsion data....")
% New: Switch off engines
p.P_PROP_ON = 0; % 0 or 1 based on if we want to switch off engines. 0: Datcom tables are POWER OFF
p.P_MAX    = 2207.27;            % W, engine power at full throttle
p.PROP_DIA = 18*0.0254;          % m
p.I_PROP   = 0.000085*1.35582;       % kg*m^2 (JSBSim value; ~0.003 for a real prop)
p.PROP_DIRECTION = 1;                % 1 = clockwise viewed from behind (JSBSim default)

p.PROP_J  = [0 0.1 0.2 0.3 0.4 0.5 0.6 0.7 0.8 1.0 1.4];
p.PROP_CT = [0.0776 0.0744 0.0712 0.0655 0.0588 0.0518 0.0419 0.0318 0.0172 -0.0058 -0.0549];
p.PROP_CP = [0.0902 0.0893 0.0880 0.0860 0.0810 0.0742 0.0681 0.0572 0.0467 0.0167 -0.0803];

%% Component build-up (thesis Appendix H code)
% For the separate wing / horizontal tail / vertical tail / fuselage blocks.
% Every coefficient here is on the wing area p.S. Angles are in rad.
% Pitch damping comes from the q*HT_ARM/V term in the tail angle of attack.
% Downwash lag (alpha-dot) is left out.
disp("Loading the Component data....")

% Wing
p.W_CL0    = 0.421;          % CLow, lift coefficient at alpha = 0
p.W_CLA    = 4.59;           % CLaw (per rad)
p.W_CDMIN  = 0.011;          % CDminw
p.W_AR     = 7.9456;         % ARw, aspect ratio
p.W_TAPER  = 0.72955;        % lambda, taper ratio
p.W_E      = 0.75;           % e, span efficiency
p.W_K      = 1/(pi*p.W_AR*p.W_E);   % Kw, induced drag factor (0.0534)
p.W_CM0    = -0.005;         % Cmw, on p.c
p.W_ARM    = -0.416*ft;      % cgw (m): wing aerodynamic centre ahead of the CG; negative = behind (-0.127)

% Horizontal tail
p.HT_CLA   = 0.76;           % CLat (per rad)
p.HT_CDMIN = 0.002;          % CDmint
p.HT_K     = 0.446;          % Kt, induced drag factor
p.HT_INC   = 2*pi/180;       % it, tail incidence (rad)
p.HT_ETA   = 1;              % nt, dynamic pressure ratio at the tail
p.HT_S     = p.S;            % St = S in the thesis code (coefficients are already on the wing area)
p.HT_ARM   = 3.5*ft;         % cgt (m): tail aerodynamic centre behind the CG (1.067)
p.HT_B     = 0.927;          % tail span (m), thesis Datcom deck: HTPLNF SSPN = 1.5208 ft per side
p.HT_AR    = 4.64;           % tail aspect ratio, from the HTPLNF planform
p.HT_TAPER = 0.571;          % tail taper ratio, HTPLNF 0.4751/0.8333

% Elevator: acts through the tail angle of attack, alpha_t = ... + ELEV_TAU*de
% Add it to the tail lift BEFORE the tail ground-effect block
p.ELEV_TAU = 0.422;          % Te

% Vertical tail
p.VT_CLA   = 0.0969;         % CLavt (per rad)
p.VT_CDMIN = 0.001;          % CDminvt
p.VT_ETA   = p.HT_ETA;       % nvt = nt
p.VT_S     = p.S;            % Svt = S in the thesis code
p.VT_ARM   = p.HT_ARM;       % cgvt = cgt

% Rudder: acts through the fin angle, (-beta + RUD_TAU*dr + r*VT_ARM/V)
p.RUD_TAU  = 0.434;          % Tr

% Fuselage
p.FUS_CMA  = 0.114;          % Cmaf (per rad), on p.c
p.FUS_CD   = 0.005;          % CDf

% Roll and aileron terms of the thesis code
p.ROLL_CLP  = -(1/12)*p.W_CLA*(1+3*p.W_TAPER)/(1+p.W_TAPER);   % Clp, roll damping (-0.705)
p.ROLL_CLB  = -0.1;          % Clb
p.ROLL_CLDR = 0.01;          % thesis "Clr", roll due to rudder. Not used for now
p.AIL_CLDA  = 0.244;         % Clda (per rad)
p.AIL_CNDA  = -0.0128;       % Cnda (per rad); the thesis yaw moment uses -Cnda*da

%% Ground effect (revision 7, Eqs. 9, 10 and 16)
% The ground effect is flown at altitude against a virtual ground:
%   hw_ge = max(hw - GE_H_GROUND, GE_SIGMA_MIN*p.b)
%   ht_ge = max(ht - GE_H_GROUND, GE_SIGMA_MIN*p.HT_B)
% hw and ht come from CONTACT_POINTS rows 1 and 2 (SITL_ContactPhysiscs)
% Wing block: hw_ge/p.b    with p.W_AR  and p.W_TAPER
% Tail block: ht_ge/p.HT_B with p.HT_AR and p.HT_TAPER
disp("Loading the Ground Effect data....")
p.GE_ON        = 1;          % 1 = ground effect on, 0 = free air
p.GE_H_GROUND  = 99;         % m above home: height of the virtual ground. 99 puts the wing near 0.4 span when flying at 100 m
p.GE_SIGMA_MIN = 0.05;       % floor on h/b, so flying below the virtual ground cannot give zero or negative heights
p.GE_BEFF      = 2.30;       % m, effective span in the downwash factor k_eps

%% Thrust as in the INDI derivation: T = T_MAX*throttle
% Not thesis data: from the propeller table above. 37.2 N at 12 m/s, 33.4 N at 20 m/s
p.T_MAX = 37.2;              % N
p.Z_T   = p.R_PROP(3);       % m, thrust line below the CG (0.1016)

%% Servos
disp("Loading Servo data....")
% Changed: Removed bullshit AI logic of all same PWM Trim
% Servo PWM ranges (per channel, same as ArduPilot SERVOn_MIN/TRIM/MAX)
% aileron elevator throttle rudder (because Channels are assigned this way)
p.PWM_MIN  = [1100; 1100; 1100; 1100];
p.PWM_TRIM = [1500; 1500; 1100; 1500];   % note: for Throttle trim = min always
p.PWM_MAX  = [1900; 1900; 1900; 1900]; 

% Arduplane default values
p.SERVO_TAU  = [0.05 0.05 0.05 0.05]';        % s, first-order lag for every channel. Thrust is the slowest
p.SERVO_RATE = [10 10 10 7]';          % rad/s -> rate at which servo can move -> faster than this and gets saturated

%% Rangefinder 
disp("Loading Rangefinder/LiDAR/RADAlt data....")
p.RNG_POS = s2b([0.9246 0 -0.0191]);
p.RNG_MAX = 50;          % m, match RNGFND1_MAX in the param file
%% Home (Waterfly Warehouse) - must match the SITL launch location
disp("Loading the Home data....")
p.HOME_LAT = 12.886097191929261;   % deg
p.HOME_LNG = 79.8657674964945;     % deg
p.H_HOME   = 0.0;                  % m (MSL)
p.HOME_HDG = deg2rad(0.0);         % rad, takeoff heading (north)
%% Simulation
disp("Loading the Simulation data....")
p.DT = 1/400;                   % fixed step (s), match SITL frame rate
p.SITL_PORT = 9002;

%% Control select - which channels YOUR controller owns
% []    = ArduPilot flies everything (option 1)
% [2]   = you own the elevator (option 4a / A)
% [2 3] = elevator + throttle (option 4b)
p.CTRL_MASK = [];
disp("Rascal parameters loaded!")
end