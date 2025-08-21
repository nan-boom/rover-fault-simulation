function results = detect_faults_baseline(scenario, baseDir, curDir, outDir)
% Compare baseline vs. a scenario, output simple baseline-difference detection results (CSV)
% scenario : only used for file naming
% baseDir  : out directory of baseline (contains telem.mat)
% curDir   : out directory of target scenario (contains telem.mat)
% outDir   : directory to save results CSV (default = curDir)

if nargin<4 || isempty(outDir), outDir = curDir; end

% Load data
S0 = load(fullfile(baseDir,'telem.mat'),'telem'); base = S0.telem;
S1 = load(fullfile(curDir, 'telem.mat'),'telem'); curr = S1.telem;

% Thresholds (tunable as needed)
thr.dv   = 0.05;            % velocity difference (m/s)
thr.dpsi = deg2rad(5);      % heading difference (rad)
thr.dr   = deg2rad(10);     % yaw rate difference (rad/s)

N = min(numel(base.time), numel(curr.time));
win = max(1, round(1/mean(diff(base.time))));  % ~1s window size

rows = [];
for k = 1:numel(curr.rover)
    v0 = base.rover(k).v(1:N);   v1 = curr.rover(k).v(1:N);
    p0 = unwrap(base.rover(k).psi(1:N)); p1 = unwrap(curr.rover(k).psi(1:N));
    r0 = base.rover(k).r(1:N);   r1 = curr.rover(k).r(1:N);

    dv   = abs(v1 - v0);
    dpsi = abs(p1 - p0);
    dr   = abs(r1 - r0);

    dvM   = movmax(dv,  [win 0], 'Endpoints','shrink');
    dpsiM = movmax(dpsi,[win 0], 'Endpoints','shrink');
    drM   = movmax(dr,  [win 0], 'Endpoints','shrink');

    flag_v   = max(dvM)   > thr.dv;
    flag_psi = max(dpsiM) > thr.dpsi;
    flag_r   = max(drM)   > thr.dr;

    % Strongest anomaly attribution (limitations can be discussed in the report)
    [~, idx] = max([max(dvM)/thr.dv, max(dpsiM)/thr.dpsi, max(drM)/thr.dr]);
    typeList = ["motor_fault","heading_sensor_bias","left_wheel_friction"];
    if ~(flag_v || flag_psi || flag_r)
        inferred = "none";
    else
        inferred = typeList(idx);
    end

    rows = [rows; table(k, flag_v, flag_psi, flag_r, string(inferred), ...
        'VariableNames',{'rover','v_flag','psi_flag','r_flag','inferred'})]; 
end

results = rows;
writetable(results, fullfile(outDir, sprintf('detections_%s.csv',scenario)));
fprintf('[detect] %s -> %s\n', scenario, fullfile(outDir, sprintf('detections_%s.csv',scenario)));
end
