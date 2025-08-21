function simulate_with_faults(stageName, faultSpec)
% General simulation (baseline / stage1 / stage2 / stage3)
% Supports optional "measurement noise" configuration:
%   noise.sigma_heading_deg (deg), noise.sigma_pos_m (m)
% Control still uses ground-truth; measurement is used for telemetry & detection:
%   headingSensorOutput = heading + bias + noise
% Save x_meas / y_meas / psi_meas for analysis
% Save telem.mat and waypoints.csv

% ---------------- Basic settings ----------------
step_size  = 0.01;   % s
end_time   = 100;    % s
roverCount = 5;
desiredVel = 0.25;   % m/s

[X,Y] = ndgrid(0:0.1:25, 0:0.1:25);
Z     = 0*X;
surface = griddedInterpolant(X,Y,Z);

planXY = generate_paths();       % cell{5}, each path is 4×2

% Output directory and safe filename
outDir = fullfile('out', char(stageName));
if ~exist(outDir,'dir'); mkdir(outDir); end
safeName = regexprep(char(stageName), '[\\/]+', '_');

constants = getConstants();
rover = repmat(objRover.empty, 1, roverCount);

for k = 1:roverCount
    sp = planXY{k}(1,:); gp = planXY{k}(end,:);
    rover(k) = objRover(k, sp, gp, desiredVel, "Rocker Bogie");

    rover(k).xo(7) = sp(1);
    rover(k).xo(8) = sp(2);
    rover(k).xo(9) = surface(sp(1),sp(2)) - 0.07;

    wpts = [planXY{k}'; surface(planXY{k}(:,1), planXY{k}(:,2))'];
    assignWaypoints(rover(k), wpts);

    getRoll(rover(k)); getPitch(rover(k)); getYaw(rover(k));

    % Default fault states
    rover(k).faultTag         = "none";
    rover(k).faultParams      = struct();
    rover(k).faultStartTime   = inf;
    rover(k).headingBias      = 0.0;
    rover(k).motorScale       = ones(1,6);
    rover(k).actuatorFriction = ones(1,6);
end

% ---------------- Fault & noise configuration ----------------
if nargin < 2 || isempty(faultSpec) || ~isstruct(faultSpec)
    faultSpec = struct('rovers',[],'tag','none','startTime',inf,'params',struct());
end
if numel(faultSpec)==0
    faultSpec = struct('rovers',[],'tag','none','startTime',inf,'params',struct());
end

% Global noise (take from the first faultSpec that has it)
noiseCfg.sigma_heading_deg = 0;   % deg
noiseCfg.sigma_pos_m       = 0;   % m
for f = 1:numel(faultSpec)
    if isfield(faultSpec(f),'noise') && ~isempty(faultSpec(f).noise)
        nz = faultSpec(f).noise;
        if isfield(nz,'sigma_heading_deg'), noiseCfg.sigma_heading_deg = nz.sigma_heading_deg; end
        if isfield(nz,'sigma_pos_m'),       noiseCfg.sigma_pos_m       = nz.sigma_pos_m;       end
        break; % use only the first one
    end
end
noiseCfg.sigma_heading_rad = deg2rad(noiseCfg.sigma_heading_deg);

% Apply fault settings
for f = 1:numel(faultSpec)
    fs = faultSpec(f);
    % Fill missing fields
    if ~isfield(fs,'rovers'),    fs.rovers = []; end
    if ~isfield(fs,'tag'),       fs.tag = 'none'; end
    if ~isfield(fs,'startTime'), fs.startTime = inf; end
    if ~isfield(fs,'params'),    fs.params = struct(); end

    rr = fs.rovers(:).';
    for r = rr
        rover(r).faultTag = string(fs.tag);

        st = fs.startTime;
        if numel(st)==1
            rover(r).faultStartTime = st;
        else
            idx = find(rr==r,1,'first');
            rover(r).faultStartTime = st( min(max(idx,1), numel(st)) );
        end

        rover(r).faultParams = fs.params;

        % Preprocess: sensor bias
        if rover(r).faultTag=="heading_sensor_bias"
            if isfield(fs.params,'bias_deg')
                rover(r).headingBias = deg2rad(fs.params.bias_deg);
            elseif isfield(fs.params,'bias_rad')
                rover(r).headingBias = fs.params.bias_rad;
            else
                rover(r).headingBias = deg2rad(5);
            end
        end
    end
end

% ---------------- Init detectors & telemetry ----------------
[det, cfg] = fault_detectors_init(step_size, roverCount, desiredVel);

T = 0:step_size:end_time; nStep = numel(T);
telem.time = T;
telem.noise = noiseCfg;  % record noise config

% Residuals
residuals.head   = nan(roverCount, nStep);
residuals.sperr  = nan(roverCount, nStep);
residuals.effort = nan(roverCount, nStep);

% Telemetry (truth & measurement)
for k = 1:roverCount
    telem.rover(k).x      = nan(1,nStep);
    telem.rover(k).y      = nan(1,nStep);
    telem.rover(k).z      = nan(1,nStep);
    telem.rover(k).v      = nan(1,nStep);
    telem.rover(k).psi    = nan(1,nStep);
    telem.rover(k).r      = nan(1,nStep);
    telem.rover(k).tag    = char(rover(k).faultTag);
    telem.rover(k).omega  = nan(nStep,6);

    % New measurement (noisy)
    telem.rover(k).x_meas   = nan(1,nStep);
    telem.rover(k).y_meas   = nan(1,nStep);
    telem.rover(k).psi_meas = nan(1,nStep);
end

telem.ms   = nan(roverCount,6,nStep);
telem.fric = nan(roverCount,6,nStep);

injApplied_motor = false(1,roverCount);
injApplied_fric  = false(1,roverCount);

% ---------------- Main simulation loop ----------------
i = 1;
for t = T
    for k = 1:roverCount

        % ---- Generate measurement noise (independent each step) ----
        dpsi = noiseCfg.sigma_heading_rad * randn();      % heading noise
        dxy  = noiseCfg.sigma_pos_m       * randn(1,2);   % position noise

        % ---- If path complete: just record truth & measurement ----
        if rover(k).pathComplete ~= 0
            % Truth
            telem.rover(k).x(i)   = rover(k).xo(7);
            telem.rover(k).y(i)   = rover(k).xo(8);
            telem.rover(k).z(i)   = rover(k).xo(9);
            telem.rover(k).v(i)   = rover(k).velocity;
            telem.rover(k).psi(i) = rover(k).xo(12);
            telem.rover(k).r(i)   = rover(k).xo(6);

            % Noisy measurement (control still uses truth)
            telem.rover(k).x_meas(i)   = rover(k).xo(7) + dxy(1);
            telem.rover(k).y_meas(i)   = rover(k).xo(8) + dxy(2);
            telem.rover(k).psi_meas(i) = rover(k).xo(12) + dpsi + rover(k).headingBias;

            % Residuals
            residuals.head(k,i)   = abs( wrapToPi( (rover(k).xo(12) + rover(k).headingBias + dpsi) - rover(k).xo(12) ) );
            residuals.sperr(k,i)  = abs(desiredVel - rover(k).velocity);
            residuals.effort(k,i) = abs(rover(k).psiCS);

            telem.ms(k,:,i)   = rover(k).motorScale;
            telem.fric(k,:,i) = rover(k).actuatorFriction;
            telem.rover(k).omega(i,:) = (rover(k).velocity/rover(k).wheel_radius) * ones(1,6);
            continue
        end

        % ---- Sensor (measured) output: bias + noise ----
        if t >= rover(k).faultStartTime && rover(k).faultTag=="heading_sensor_bias"
            rover(k).headingSensorOutput = rover(k).xo(12) + rover(k).headingBias + dpsi;
        else
            rover(k).headingSensorOutput = rover(k).xo(12) + dpsi;
        end

        % ---- Actuator fault injection ----
        if t >= rover(k).faultStartTime
            switch rover(k).faultTag
                case "motor_fault"
                    if ~injApplied_motor(k)
                        if isfield(rover(k).faultParams,'motor_scale')
                            ms = rover(k).faultParams.motor_scale;
                            if isscalar(ms), ms = ms*ones(1,6); end
                            rover(k).motorScale = ms(1:6);
                        else
                            rover(k).motorScale = [0.5 1 0.5 1 0.5 1];
                        end
                        injApplied_motor(k) = true;
                    end

                case "left_wheel_friction"
                    if ~injApplied_fric(k)
                        mu = 8.0;
                        if isfield(rover(k).faultParams,'mu'); mu = rover(k).faultParams.mu; end
                        base = rover(k).actuatorFriction;
                        base([1 3 5]) = mu;      % left wheels
                        rover(k).actuatorFriction = base;
                        injApplied_fric(k) = true;
                    end
            end
        end

        % ---- Path / control update (still use truth) ----
        rover(k).updateVelocity();
        R = distanceToWaypoint(rover(k));
        waypointIncrementer(rover(k), R);

        if size(rover(k).waypoints,2) < rover(k).waypointCounter
            rover(k).pathComplete = 1;
        else
            psiLOS = findLOSAngle(rover(k));            % desired heading (truth)
            mapPsi(rover(k), psiLOS, step_size);
            headingControl(rover(k), constants.pid_heading,  step_size);
            velocityControl(rover(k), constants.pid_velocity, step_size);
            u = [rover(k).velCS; rover(k).psiCS];

            DHTables    = getDhTransform(rover(k));
            rover(k).xo = euler(rover(k), step_size, u, DHTables);

            zr = surface(rover(k).xo(7), rover(k).xo(8));
            rover(k).xo(9) = zr - 0.07;
            for w = 1:6
                rover(k).wheel_position(w,3) = surface(rover(k).wheel_position(w,1), rover(k).wheel_position(w,2));
            end
        end

        % ---- Telemetry: truth + noisy measurement ----
        telem.rover(k).x(i)   = rover(k).xo(7);
        telem.rover(k).y(i)   = rover(k).xo(8);
        telem.rover(k).z(i)   = rover(k).xo(9);
        telem.rover(k).v(i)   = rover(k).velocity;
        telem.rover(k).psi(i) = rover(k).xo(12);
        telem.rover(k).r(i)   = rover(k).xo(6);

        telem.rover(k).x_meas(i)   = rover(k).xo(7) + dxy(1);
        telem.rover(k).y_meas(i)   = rover(k).xo(8) + dxy(2);
        telem.rover(k).psi_meas(i) = rover(k).headingSensorOutput;  % already contains bias+noise

        telem.rover(k).omega(i,:) = (rover(k).velocity/rover(k).wheel_radius) * ones(1,6);

        [det(k), r_head, r_sperr, r_eff, ~] = fault_detectors_step(det(k), rover(k), cfg);
        residuals.head(k,i)   = r_head;
        residuals.sperr(k,i)  = r_sperr;
        residuals.effort(k,i) = r_eff;
    end
    i = i + 1;
end

% ---------------- Save & plot ----------------
save(fullfile(outDir,'telem.mat'), 'telem');

% Export events, metrics (if function exists)
if exist('export_fault_data','file') == 2
    export_fault_data(outDir, telem, rover, det, residuals);
end

% Path plot
traj = cell(roverCount,1);
for k = 1:roverCount
    traj{k} = [telem.rover(k).x(:), telem.rover(k).y(:)];
end
[detPos, detLabel, ~] = fault_finalize_detections(det, telem);
faultInfo.pos = detPos; faultInfo.label = detLabel;

pathsPng = fullfile(outDir, sprintf('paths_%s.png', safeName));
plot_paths_baseline_style(X, Y, Z, planXY, traj, faultInfo, pathsPng);

% Waypoints: one row per rover
xCols = nan(roverCount,4);
yCols = nan(roverCount,4);
for k = 1:roverCount
    pts = planXY{k};
    n = size(pts,1);
    tmpx = nan(1,4); tmpy = nan(1,4);
    tmpx(1:min(n,4)) = pts(1:min(n,4),1).';
    tmpy(1:min(n,4)) = pts(1:min(n,4),2).';
    xCols(k,:) = tmpx; yCols(k,:) = tmpy;
end
wpTbl = table((1:roverCount).', xCols(:,1),xCols(:,2),xCols(:,3),xCols(:,4), ...
                            yCols(:,1),yCols(:,2),yCols(:,3),yCols(:,4), ...
              'VariableNames', {'rover','x1','x2','x3','x4','y1','y2','y3','y4'});
writetable(wpTbl, fullfile(outDir,'waypoints.csv'));

% Branch plotting
isFric = false;
if isstruct(faultSpec)
    try
        isFric = any(strcmpi({faultSpec.tag}, 'left_wheel_friction'));
    catch
        if isfield(faultSpec,'tag'), isFric = strcmpi(faultSpec.tag,'left_wheel_friction'); end
    end
end
if isFric && exist('plot_friction_timeseries','file')==2
    plot_friction_timeseries(telem, det, cfg, safeName, outDir);
elseif exist('plot_rover_timeseries','file')==2
    plot_rover_timeseries(telem, residuals, det, cfg, safeName, desiredVel, outDir);
end
end
