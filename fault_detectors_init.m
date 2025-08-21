function [det, cfg] = fault_detectors_init(step_size, roverCount, desiredVel)
% Initialize fault detectors

%% Basic
cfg.dt         = step_size;
cfg.desiredVel = desiredVel;
cfg.k_cmd2r    = 0.8;

cfg.names.motor_fault         = 'motor_fault';
cfg.names.heading_sensor_bias = 'heading_sensor_bias';
cfg.names.left_wheel_friction = 'left_wheel_friction';

%% Startup blanking / confirmation / sliding window
cfg.blank_sec   = 2.0;
cfg.blank_steps = max(1, round(cfg.blank_sec/cfg.dt));
cfg.N_confirm   = 3;
cfg.WIN         = max(3, round(0.5/cfg.dt));   % ~0.5 s

%% Motion gating
cfg.arm_after_sec   = 2.8;
cfg.v_arm_ratio     = 0.70;
cfg.turn_quiet_rads = deg2rad(3.0);
cfg.low_turn_rads   = deg2rad(2.0);

%% Fixed thresholds
TH.heading_bias = deg2rad(2.0);
TH.speed_err    = 0.04;
TH.psi_effort   = 0.36;
TH.slow_ratio   = 0.90;
TH.r_small      = deg2rad(2.0);

%% Friction detection (changed to left-right comparison)
cfg.N_confirm_fric     = 2;          % consecutive confirmation frames
cfg.min_speed_for_fric = 0.20 * cfg.desiredVel;  % minimum speed threshold
TH.dOmega              = 0.5;        % left-right avg angular velocity difference threshold (rad/s), tunable in simulation

cfg.TH = TH;

%% Construct detector state for each rover
base.seen        = 0;
base.cruise_cnt  = 0;
base.lastPsi     = NaN;
base.hit_time    = NaN;

base.hit_heading = false;
base.hit_motor   = false;
base.hit_stuck   = false;

base.cnt_head  = 0;
base.cnt_motor = 0;
base.cnt_stuck = 0;

base.dbg_cnt = 0;

base.buf_head   = zeros(1,0);
base.buf_sperr  = zeros(1,0);
base.buf_effort = zeros(1,0);

% Added left-right wheel speed difference buffer (for debugging)
base.buf_dOmega = zeros(1,0);

base.pos   = [NaN NaN NaN];
base.label = "";

det = repmat(base, 1, roverCount);
end
