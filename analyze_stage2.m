function analyze_stage2(stageDir)
% ANALYZE_STAGE2  Analyze simulation results in out/stage2/* (with or without noise)
% Generates:
%   out/stage2/analysis_overview.csv
%   out/stage2/events.csv
%   out/stage2/fig_success_rate.png
%   out/stage2/fig_avg_first_time.png
%   out/stage2/fig_avg_mindist.png
%
% Usage:
%   analyze_stage2           % default path: out/stage2
%   analyze_stage2('mydir')  % custom directory

% ---------- Parameters ----------
if nargin < 1 || isempty(stageDir)
    stageDir = fullfile('out','stage2');
end
reach_thr_m = 0.20;     % Distance threshold (meters) to consider reaching the goal

% ---------- Enumerate scenario folders ----------
if ~exist(stageDir,'dir')
    error('Directory not found: %s', stageDir);
end
S = dir(stageDir);
S = S([S.isdir]);
S = S(~ismember({S.name},{'.','..'}));  % Keep only subfolders
if isempty(S)
    warning('No scenario folders found under %s.', stageDir);
end

% ---------- Per-scenario statistics ----------
overview_rows = {};  % Scenario summary: scenario, total, success, fail, avg_time, avg_min_dist, success_rate
events_rows   = {};  % Detailed records: scenario, rover, reached, first_time_s, min_goal_dist_m

for i = 1:numel(S)
    scenName = S(i).name;
    scenPath = fullfile(stageDir, scenName);
    telemMat = fullfile(scenPath, 'telem.mat');
    if ~exist(telemMat,'file')
        fprintf('[skip] %s has no telem.mat\n', scenPath);
        continue;
    end

    data = load(telemMat, 'telem');
    telem = data.telem;

    % Defensive check for N
    if ~isfield(telem,'rover') || isempty(telem.rover)
        fprintf('[skip] %s telem.rover is empty\n', scenPath);
        continue;
    end
    N = numel(telem.rover);

    % Per-rover metrics
    reached      = false(1,N);
    first_time_s = nan(1,N);
    min_dist_m   = nan(1,N);

    for k = 1:N
        x = telem.rover(k).x(:);
        y = telem.rover(k).y(:);

        % Goal point (last valid trajectory point; if gp is saved, can replace with gp{k})
        [gx, gy] = lastFiniteXY(x,y);

        % Distance curve to goal and minimum distance
        d = hypot(x - gx, y - gy);
        min_dist_m(k) = min(d, [], 'omitnan');

        % Reached determination & first arrival time
        isR = d < reach_thr_m;
        if any(isR)
            reached(k) = true;
            idx = find(isR, 1, 'first');
            if isfield(telem,'time') && numel(telem.time) >= idx
                first_time_s(k) = telem.time(idx);
            else
                first_time_s(k) = idx; % Fallback to index if no time vector (rare case)
            end
        else
            reached(k) = false;
        end

        % Record into events
        events_rows(end+1, :) = {scenName, k, reached(k), first_time_s(k), min_dist_m(k)};
    end

    % Scenario-level summary
    nSucc = sum(reached);
    nFail = N - nSucc;
    avg_time      = mean(first_time_s(reached), 'omitnan');  % Average only for successful rovers
    avg_min_dist  = mean(min_dist_m, 'omitnan');
    succ_rate     = nSucc / N;

    overview_rows(end+1, :) = {scenName, N, nSucc, nFail, avg_time, avg_min_dist, succ_rate}; 

    % Console feedback
    fprintf('[%s] reached=%d/%d  mission_success=%d  (K=%d)\n', ...
        scenName, nSucc, N, double(nSucc>=3), 3);
end

% ---------- Output CSV ----------
% Overview
T_ov = cell2table(overview_rows, ...
    'VariableNames', {'scenario','total_rovers','success','fail', ...
                      'avg_time','avg_min_dist','success_rate'});
writetable(T_ov, fullfile(stageDir, 'analysis_overview.csv'));

% Detailed events
T_ev = cell2table(events_rows, ...
    'VariableNames', {'scenario','rover','reached','first_time_s','min_goal_dist_m'});
writetable(T_ev, fullfile(stageDir, 'events.csv'));

fprintf('Written: %s\n', fullfile(stageDir,'analysis_overview.csv'));
fprintf('Written: %s\n', fullfile(stageDir,'events.csv'));

% ---------- Plot figures (saved as PNG in stageDir) ----------
try
    % 1) Success rate
    fig = figure('Color','w','Position',[100 100 900 500]);
    bar(T_ov.success_rate);
    ylim([0 1]); grid on;
    xticklabels(T_ov.scenario); xtickangle(25);
    ylabel('success rate'); title('Stage2 success rate by scenario');
    hold on; yline(3/5,'k--','K=3/5','LabelHorizontalAlignment','left');
    saveas(fig, fullfile(stageDir,'fig_success_rate.png'));
    close(fig);

    % 2) Average first arrival time (only successful rovers)
    fig = figure('Color','w','Position',[100 100 900 500]);
    bar(T_ov.avg_time);
    grid on; xticklabels(T_ov.scenario); xtickangle(25);
    ylabel('time (s)'); title('Stage2 average first arrival time');
    saveas(fig, fullfile(stageDir,'fig_avg_first_time.png'));
    close(fig);

    % 3) Average minimum goal distance
    fig = figure('Color','w','Position',[100 100 900 500]);
    bar(T_ov.avg_min_dist);
    grid on; xticklabels(T_ov.scenario); xtickangle(25);
    ylabel('distance (m)'); title('Stage2 average minimum goal distance');
    saveas(fig, fullfile(stageDir,'fig_avg_mindist.png'));
    close(fig);
catch ME
    warning('Error during plotting: %s (CSV outputs are not affected)', ME.message);
end

end % ==== End of main function ====


% ====== Helper function: take the last valid (x,y) as goal point ======
function [gx, gy] = lastFiniteXY(x,y)
ix = find(isfinite(x), 1, 'last');
iy = find(isfinite(y), 1, 'last');
if isempty(ix) || isempty(iy)
    % Fallback: use last elements
    gx = x(end); gy = y(end);
else
    % Take the "latest" index among both, ensure x/y sync
    i = min(ix, iy);
    gx = x(i); gy = y(i);
end
end
