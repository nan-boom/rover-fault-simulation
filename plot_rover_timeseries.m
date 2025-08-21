function plot_rover_timeseries(telem, residuals, det, cfg, stageName, desiredVel, outDir)
% One figure per rover:
%   Top  - raw signals (optionally overlay baseline)
%   Bottom - detection residuals + threshold + hit time
%
% telem:     struct (contains telem.time, telem.rover(k).v/psi/r)
% residuals: struct (contains residuals.head/sperr/effort; aligned with telem.time)
% det:       array output of fault_detectors_step (contains hit_*, hit_time, label, pos)
% cfg:       struct from fault_detectors_init (contains TH, etc.)
% stageName: 'stage1/motor_x3' / 'stage1/sensor_x3' / 'stage1/left friction x3', etc.
% desiredVel: desired speed (only for title/description; residuals are already in residuals)
% outDir:    output directory

if nargin < 7 || isempty(outDir), outDir = pwd; end
if ~exist(outDir,'dir'), mkdir(outDir); end

% Identify scenario type
sn = lower(string(stageName));
isMotor = contains(sn,'motor');
isSens  = contains(sn,'sensor');
isFric  = contains(sn,'friction') || contains(sn,'stuck');

% Baseline (if exists, overlay it)
parts   = split(string(stageName), '/');
baseMat = fullfile('out', parts{1}, 'baseline', 'telem.mat');
hasBase = exist(baseMat,'file') == 2;
if hasBase
    Sbase = load(baseMat); telem_b = Sbase.telem;
end

T   = telem.time(:);
nR  = numel(telem.rover);

for k = 1:nR
    % ------- Top: raw variables (for intuitive comparison) -------
    if isMotor
        y_fault = telem.rover(k).v(:);            ylabTop = 'Speed (m/s)';
        if hasBase, y_base = interp1(telem_b.time(:), telem_b.rover(k).v(:), T, 'linear','extrap'); end

        % ------- Bottom: residual and threshold (same as algorithm) -------
        r_det   = residuals.sperr(k,:).';         % |v_ref - v|
        thr     = cfg.TH.speed_err;
        hitFlag = isfield(det(k),'hit_motor')   && det(k).hit_motor;
        hitTime = iff(hitFlag, det(k).hit_time, NaN);
        rLabel  = '|v_{ref} - v| (m/s)';

    elseif isSens
        % Heading (deg) only for intuition in top plot; residual uses r_head (rad)
        y_fault = rad2deg(telem.rover(k).psi(:)); ylabTop = '\psi (deg)';
        if hasBase, y_base = rad2deg(interp1(telem_b.time(:), telem_b.rover(k).psi(:), T,'linear','extrap')); end

        r_det   = residuals.head(k,:).';          % rad
        thr     = cfg.TH.heading_bias;            % rad
        hitFlag = isfield(det(k),'hit_heading') && det(k).hit_heading;
        hitTime = iff(hitFlag, det(k).hit_time, NaN);
        rLabel  = '|bias| (rad)';                 % (if needed, convert to deg by *180/pi, update thr too)

    elseif isFric
        % Yaw rate (deg/s) for intuition in top plot; residual per algorithm: |r| (rad/s)
        y_fault = rad2deg(telem.rover(k).r(:));   ylabTop = 'r (deg/s)';
        if hasBase, y_base = rad2deg(interp1(telem_b.time(:), telem_b.rover(k).r(:), T,'linear','extrap')); end

        r_det   = abs(telem.rover(k).r(:));       % rad/s
        thr     = cfg.TH.fric_r_rate_min;         % rad/s
        hitFlag = isfield(det(k),'hit_stuck')   && det(k).hit_stuck;
        hitTime = iff(hitFlag, det(k).hit_time, NaN);
        rLabel  = '|r| (rad/s)';

    else
        % Fallback: plot speed
        y_fault = telem.rover(k).v(:);            ylabTop = 'Speed (m/s)';
        if hasBase, y_base = interp1(telem_b.time(:), telem_b.rover(k).v(:), T,'linear','extrap'); end

        r_det   = residuals.sperr(k,:).';
        thr     = cfg.TH.speed_err;
        hitFlag = false; hitTime = NaN;
        rLabel  = '|v_{ref} - v| (m/s)';
    end

    % Figure window
    f = figure('Color','w','Position',[90 90 1100 760]);
    tl = tiledlayout(2,1,'TileSpacing','compact','Padding','compact');
    title(tl, sprintf('Rover %d  -  %s', k, strrep(char(stageName),'_','\_')), 'FontWeight','bold');

    % ===== Top: raw variables (optionally overlay baseline) =====
    nexttile; hold on; grid on
    plot(T, y_fault, 'b','LineWidth',1.6, 'DisplayName','fault');
    if hasBase, plot(T, y_base, 'k--','LineWidth',1.1, 'DisplayName','baseline'); end
    ylabel(ylabTop);
    if hasBase, legend('Location','best'); end
    if ~isnan(hitTime)
        xline(hitTime, ':', 'Color',[0.4 0.4 0.4],'LineWidth',1.2);
    end

    % ===== Bottom: residual + threshold + detection time =====
    nexttile; hold on; grid on
    plot(T, abs(r_det), 'b','LineWidth',1.8, 'DisplayName','residual');
    yline(thr, 'r--','LineWidth',1.4, 'DisplayName','threshold');
    xlabel('Time (s)'); ylabel(rLabel);
    legend('Location','best');

    if ~isnan(hitTime)
        yl = ylim;
        plot([hitTime hitTime], [0 yl(2)], '-', 'Color',[0.6 0 0.8], 'LineWidth',1.2);
        text(hitTime, yl(1)+0.85*(yl(2)-yl(1)), sprintf('Detected @ %.2fs', hitTime), ...
             'Color',[0.85 0 0.85], 'FontWeight','bold');
    end

    % Save
    fname = sprintf('detect_rover%d.png', k);
    saveas(f, fullfile(outDir, fname));
    close(f);
end
end

% Compact if-else inline helper
function v = iff(cond, a, b)
if cond, v = a; else, v = b; end
end
