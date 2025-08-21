function [det_k, r_head, r_sperr, r_eff, hitInfo] = fault_detectors_step(det_k, rover_k, cfg)
% Unified detector step update:
% Rule 1: Heading sensor bias
% Rule 2: Motor fault
% Rule 3: Left-wheel friction (left-right comparison method)

% ---------- Output preset ----------
hitInfo.just_hit = false;
hitInfo.type     = "";

% ---------- Compatibility with old structure ----------
must = {@(f)dflt(f,'buf_head',zeros(1,0)), ...
        @(f)dflt(f,'buf_sperr',zeros(1,0)), ...
        @(f)dflt(f,'buf_effort',zeros(1,0)), ...
        @(f)dflt(f,'cnt_head',0), @(f)dflt(f,'cnt_motor',0), @(f)dflt(f,'cnt_stuck',0), ...
        @(f)dflt(f,'lastPsi',NaN), @(f)dflt(f,'seen',0), ...
        @(f)dflt(f,'hit_heading',false), @(f)dflt(f,'hit_motor',false), @(f)dflt(f,'hit_stuck',false), ...
        @(f)dflt(f,'hit_time',NaN), @(f)dflt(f,'pos',[NaN NaN NaN]), @(f)dflt(f,'label',"")};
for i=1:numel(must); det_k = must{i}(det_k); end

% ================= Measurements / residuals =================
psi_meas = rover_k.headingSensorOutput;     % sensor reading
psi_true = rover_k.xo(12);                  % ground truth
r_head   = abs(wrapToPi(psi_meas - psi_true));  % heading deviation
r_sperr  = abs(cfg.desiredVel - rover_k.velocity); % speed residual
r_eff    = abs(rover_k.psiCS);                   % steering effort
r_rate   = rover_k.xo(6);                        % yaw rate

% ================= Counters / sliding window =================
det_k.seen = det_k.seen + 1;
det_k.buf_head   = push_clip(det_k.buf_head,  r_head,  cfg.WIN);
det_k.buf_sperr  = push_clip(det_k.buf_sperr, r_sperr, cfg.WIN);
det_k.buf_effort = push_clip(det_k.buf_effort,r_eff,   cfg.WIN);

% ================= Turn gating =================
if isnan(det_k.lastPsi), det_k.lastPsi = psi_true; end
dpsi           = (psi_true - det_k.lastPsi)/cfg.dt;  % rad/s
det_k.lastPsi  = psi_true;

isQuietTurn = abs(dpsi) < cfg.turn_quiet_rads;   % not a sharp turn
isLowTurn   = abs(dpsi) < cfg.low_turn_rads;     % small-angle turn
isLittleR   = abs(r_rate) < cfg.TH.r_small;      % |r| is very small

% ================= Cruise unlock =================
isCruiseV = (rover_k.velocity > cfg.v_arm_ratio*cfg.desiredVel);
if isCruiseV && isQuietTurn
    det_k.cruise_cnt = det_k.cruise_cnt + 1;
else
    det_k.cruise_cnt = 0;
end
isArmedCommon = (det_k.seen >= cfg.blank_steps) && ...
                ((det_k.seen*cfg.dt) > cfg.arm_after_sec) && ...
                (det_k.cruise_cnt >= 5);

% ================= Startup blanking =================
if det_k.seen <= cfg.blank_steps
    return
end

% =========================================================
% Rule 1: Heading Sensor Bias
% =========================================================
if ~det_k.hit_heading && numel(det_k.buf_head)==cfg.WIN
    if mean(det_k.buf_head) > cfg.TH.heading_bias && isQuietTurn
        det_k.cnt_head = det_k.cnt_head + 1;
    else
        det_k.cnt_head = 0;
    end
    if det_k.cnt_head >= cfg.N_confirm
        det_k.hit_heading = true;
        det_k.hit_time    = det_k.seen*cfg.dt;
        det_k.pos         = [rover_k.xo(7), rover_k.xo(8), rover_k.xo(9)];
        det_k.label       = "heading bias";
        hitInfo.just_hit  = true;
        hitInfo.type      = "heading bias";
        return
    end
end

% =========================================================
% Rule 2: Motor Fault
% =========================================================
if ~det_k.hit_motor && numel(det_k.buf_sperr)==cfg.WIN
    isSlowRel = rover_k.velocity < cfg.TH.slow_ratio*cfg.desiredVel; % relatively slow
    isSlowAbs = max(det_k.buf_sperr)  > cfg.TH.speed_err;            % absolute speed error
    isEffort  = max(det_k.buf_effort) > cfg.TH.psi_effort;           % effort peak

    hit_motor_now = isArmedCommon && ...
                    (isSlowRel || isSlowAbs) && ...
                    (isEffort  || isLittleR) && ...
                    isLowTurn;

    det_k.cnt_motor = step_count(det_k.cnt_motor, hit_motor_now);

    if det_k.cnt_motor >= cfg.N_confirm
        det_k.hit_motor = true;
        if isnan(det_k.pos(1)), det_k.pos = [rover_k.xo(7), rover_k.xo(8), rover_k.xo(9)]; end
        if det_k.label=="",    det_k.label = "motor fault"; end
        det_k.hit_time   = det_k.seen*cfg.dt;
        hitInfo.just_hit = true;
        hitInfo.type     = "motor fault";
        return
    end
end

% =========================================================
% Rule 3: Left-wheel friction (left-right comparison method)
% =========================================================
if ~det_k.hit_stuck
    % Left and right wheel angular velocities
    omega_left  = mean([rover_k.xo(19), rover_k.xo(21), rover_k.xo(23)]);
    omega_right = mean([rover_k.xo(20), rover_k.xo(22), rover_k.xo(24)]);
    dOmega = abs(omega_left - omega_right);

    % Condition: unlocked + sufficient speed + large left-right difference
    hit_fric_now = isArmedCommon && (rover_k.velocity > cfg.min_speed_for_fric) && ...
                   (dOmega > cfg.TH.dOmega);

    det_k.cnt_stuck = step_count(det_k.cnt_stuck, hit_fric_now);

    if det_k.cnt_stuck >= cfg.N_confirm_fric
        det_k.hit_stuck = true;
        if isnan(det_k.pos(1)), det_k.pos = [rover_k.xo(7), rover_k.xo(8), rover_k.xo(9)]; end
        if det_k.label=="",    det_k.label = "left_wheel_friction"; end
        det_k.hit_time   = det_k.seen*cfg.dt;
        hitInfo.just_hit = true;
        hitInfo.type     = "left_wheel_friction";
        det_k.cnt_stuck  = 0;
        return
    end
end

end

% ================= Helper functions =================
function s = dflt(s, field, val)
if ~isfield(s, field), s.(field) = val; end
end

function buf = push_clip(buf, v, WIN)
buf = [buf v];
if numel(buf) > WIN, buf(1) = []; end
end

function c = step_count(c, cond)
if cond, c = c + 1; else, c = 0; end
end
