%% constants.m – Parameters for scara_sw_test.slx (1st arm of SCARA, SW simulation)
%
%  What it does: Loads all workspace parameters needed by scara_sw_test.slx:
%                - Physical model of the 1st SCARA arm (15 cm length, ABS plastic)
%                - DC motor GA25-370 + gearbox + encoder model (from CV3/CV4, no backlash)
%                - Software and mechanical angle limits (-120° to +120°, i.e., 240° range)
%                - Controller parameters (P, PD, PID, Cascade, Relay)
%
%  Usage:        Run this script (F5) before running scara_sw_test.slx
%                (also called automatically by the model's PreLoadFcn / InitFcn).
% -------------------------------------------------------------------------

Ts = 1e-3;                 % [s] Discrete sample time (1 ms, same as CV1–CV6)

%% 1. Physical Parameters of SCARA 1st Arm (15 cm, ABS Plastic)
L_arm   = 0.15;            % [m] Length of the 1st SCARA arm (15 cm)
w_arm   = 0.025;           % [m] Effective width of the arm cross-section (2.5 cm)
h_arm   = 0.008;           % [m] Effective thickness/height of the arm (8 mm)
rho_ABS = 1040;            % [kg/m^3] Density of ABS plastic (~1.04 g/cm^3)
infill  = 0.50;            % [-] 3D-print effective infill factor (0.5 = 50% infill, 1.0 = solid)

% Mass and moment of inertia of the 1st arm about the joint axis (rod pivoted at one end)
V_arm   = L_arm * w_arm * h_arm;                              % [m^3] Geometric volume
m_arm   = rho_ABS * V_arm * infill;                           % [kg] Arm mass (~15.6 g)
J_arm   = (1/3) * m_arm * L_arm^2 + (1/12) * m_arm * w_arm^2; % [kg*m^2] Arm moment of inertia

%% 2. Encoder, Angle Limits (240° Range) & Driver Protection (CV3)
PPR        = 11;           % [pulses/rev] Motor shaft encoder pulses per channel
gear_ratio = 45;           % [-] Nominal gearbox ratio (~1:45)
CPR        = 1972;         % [counts/rev] Quadrature counts per output shaft turn (4 * PPR * i)
i_gear     = CPR / (4 * PPR); % [-] Exact gear ratio from CPR (~44.82)
enc_sign   = +1;           % [-] Encoder direction sign (+1: CW increases counter)

% Angle limits: 240° total range (-120° to +120° around 0° home position)
% Note: Using [-120, +120] keeps home (0°) at the center of the workspace so
% the arm does not start on an active limit switch at t = 0.
% (If 0..240° is desired instead, set theta_min = 0; theta_max = 240;)
theta_min      = -120;     % [deg] Software CCW limit
theta_max      = +120;     % [deg] Software CW limit
theta_mech_min = theta_min - 5; % [deg] Physical hard-stop CCW (-125°, 5° coast margin)
theta_mech_max = theta_max + 5; % [deg] Physical hard-stop CW (+125°, 5° coast margin)

% TB6612FNG driver cap and stall protection
u_max   = 0.60;            % [-] Max PWM duty cycle (60% -> ~1.0 A continuous limit)
N       = 10;              % [-] Speed filter window (samples) for stall watcher
stall_u = 0.30;            % [-] Stall watcher duty threshold: |u| > stall_u ...
stall_w = 5;               % [deg/s] ... and |omega| < stall_w ...
stall_t = 0.5;             % [s] ... for longer than stall_t -> trips stall latch

%% 3. DC Motor Model (GA25-370 + 15 cm ABS Arm, Horizontal Plane, No Backlash)
% Base motor parameters (from CV3/CV4 station identification)
V_M       = 12.0;          % [V] Supply voltage
R_mot     = 6.7;           % [Ohm] Winding resistance (03_znalosti_03, sec. 1.5)
R_drv     = 0.5;           % [Ohm] TB6612FNG H-bridge resistance
R_tot     = R_mot + R_drv; % [Ohm] Total loop resistance (7.2 Ohm)

K         = 791;           % [deg/s per unit duty] Steady-state velocity gain
tau_motor = 0.035;         % [s] Base mechanical time constant (motor + unloaded hub)
u0        = 0.07;          % [-] Dead-band duty (dry Coulomb friction in gearbox)

% Effect of the 15 cm ABS arm inertia on mechanical time constant tau:
% From 03_znalosti_03 (eq. 4): tau = J_out / b_eq_out, where electromagnetic
% damping reflected to output shaft is b_eq_out = i^2 * (kt * ke) / R_tot.
ke_mot    = V_M / (i_gear * (K * pi / 180));      % [V*s/rad] Back-EMF / torque constant
b_eq_out  = (i_gear^2) * (ke_mot^2) / R_tot;      % [N*m*s/rad] Reflected damping at output
d_tau_arm = J_arm / b_eq_out;                     % [s] Time constant increase from ABS arm
tau       = tau_motor + d_tau_arm;                % [s] Total time constant (motor + ABS arm)

%% 4. Controller Design (Znalosti 04, Tuned for Motor + SCARA Arm)
zeta_P = 1.0;                                     % Critical damping for zero overshoot
Kp_P   = 1 / (4 * zeta_P^2 * tau * K);            % P position gain

wn     = 40;  zeta = 1.0;                         % PD/PID natural frequency & damping (zeta=1 -> no overshoot)
Kp_PD  = wn^2 * tau / K;                          % PD proportional gain
Kd_PD  = (2 * zeta * wn * tau - 1) / K;           % PD derivative gain
Ki_PID = Kp_PD / (10 / wn);                       % PID integral gain (Ti = 10/wn)

tau_cl = tau / 4;                                 % Inner PI speed loop closed-loop time constant
Kv     = tau / (K * tau_cl);                      % Inner PI speed proportional gain
Kiv    = Kv / tau;                                % Inner PI speed integral gain (pole cancellation)

%% 5. Controller Mode & Simulation Parameters (Same Names as cv4_hotovy.slx)
MODE    = 4;               % 0 manual u_manual, 1 P, 2 PD, 3 PID, 4 cascade, 5 relay, 6 my controller
REF     = 90;              % [deg] Target joint angle (within -120° .. +120°)
PROFILE = 1;               % 1 = trapezoidal velocity profile, 0 = step reference
VMAX    = round(0.6 * K * (u_max - u0));   % [deg/s] Max profile velocity
AMAX    = round(VMAX / (3 * tau), -1);     % [deg/s^2] Max profile acceleration
KP      = Kp_P;            % P gain (MODE 1–3)
KI      = Ki_PID;          % I gain (MODE 3)
KD      = Kd_PD;           % D gain (MODE 2, 3)
D_MEAS  = 1;               % 1 = derivative on measurement (-omega_c), 0 = derivative on error
AW      = 1;               % 1 = anti-windup clamping enabled
KPOS    = 12;              % [1/s] Cascade outer P gain: omega_ref = KPOS * e
KV      = Kv;              % Cascade inner speed P gain
KIV     = Kiv;             % Cascade inner speed I gain
FF      = 1;               % 1 = velocity/duty feedforward in cascade
RELAY_D = 0.4;             % Relay amplitude (MODE 5, Ziegler-Nichols)
FB_SIGN = -1;              % Feedback sign: e = r + FB_SIGN * theta
N_CTRL  = 10;              % Controller speed estimation window (1..50 samples)
DIV     = 1;               % Controller period multiplier (T_ctrl = DIV * Ts)
DIST    = 0;               % Input disturbance added to duty cycle u
U0C     = 1;               % 1 = dead-band compensation enabled

% Panel / runtime control variables (enable = 1 so simulation runs immediately)
u_manual       = 0;
enable         = 1;
brake_at_limit = 1;
home_cmd       = 0;
stall_reset    = 0;

fprintf('\n--- constants.m (SCARA 1st Arm SW Simulation) ---\n');
fprintf('SCARA Arm 1 (ABS): L = %.0f cm, m = %.1f g, J_arm = %.2e kg*m^2\n', ...
        L_arm*100, m_arm*1000, J_arm);
fprintf('Motor + Arm:       K = %.0f deg/s, tau = %.2f ms (motor %.1f ms + arm %.2f ms), u0 = %.3f\n', ...
        K, tau*1e3, tau_motor*1e3, d_tau_arm*1e3, u0);
fprintf('Angle Limits:      software [%+d°, %+d°] (240° range), mech stops [%+d°, %+d°]\n', ...
        theta_min, theta_max, theta_mech_min, theta_mech_max);
fprintf('Cascade (MODE 4):  KPOS = %g, KV = %.5f, KIV = %.4f | Profile: VMAX = %g deg/s, AMAX = %g deg/s^2\n', ...
        KPOS, KV, KIV, VMAX, AMAX);
fprintf('Default Run:       MODE = %d, PROFILE = %d, enable = %d, REF = %+g°\n', ...
        MODE, PROFILE, enable, REF);
fprintf('-------------------------------------------------\n\n');
