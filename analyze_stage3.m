function analyze_stage3(stageDir, K, reachThresh)
% ANALYZE_STAGE3  Analyze results of all mixed-fault runs in out/stage3 (with multiple random seeds)
%
% Usage:
%   analyze_stage3;                      % Default: directory out/stage3,   K=4/5,  r=0.2m
%   analyze_stage3('out/stage3', 4, 0.2) % Manual specification
%
% Outputs:
%   out/stage3/analysis_overview.csv    % One row per scenario (summary metrics)
%   out/stage3/events.csv               % One row per rover (detailed results)
%   out/stage3/fig_success_rate.png
%   out/stage3/fig_avg_first_time.png
%   out/stage3/fig_avg_mindist.png

% -------- Parameters and defaults --------
if nargin < 1 || isempty(stageDir),   stageDir    = 'out/stage3'; end
if nargin < 2 || isempty(K),          K           = 4;            end   % At least 4/5 success
if nargin < 3 || isempty(reachThresh),reachThresh = 0.05;          end   % Goal radius (m)

% -------- Enumerate scenario folders --------
if ~isfolder(stageDir)
    error('Directory not found: %s', stageDir);
end
dd = dir(stageDir);
dd = dd([dd.isdir]);
dd = dd(~ismember({dd.name},{'.','..'}));   % Filter out . and ..

if isempty(dd)
    warning('No scenario subfolders found under %s.', stageDir);
end

% -------- Containers for statistics --------
overview  = {};   % One row per scenario
events    = {};   % One row per rover

% Event table header (to be assembled later)
ev_hdr = {'scenario','rover','reached','first_time_s','min_goal_dist_m'};

% -------- Iterate over scenarios --------
for s = 1:numel(dd)
    scenName = dd(s).name;
    scenPath = fullfile(stageDir, scenName, 'telem.mat');
    if ~exist(scenPath,'file')
        fprintf('[skip] %s has no telem.mat\n', scenName);
        continue;
    end

    % Load telem
    S = load(scenPath); 
    if ~isfield(S,'telem')
        fprintf('[warn] %s has no variable telem\n', scenName);
        continue;
    end
    telem = S.telem;

    % Basic info
    if isfield(telem,'rover')
        N = numel(telem.rover);
    else
        N = 0;
    end
    if N==0
        fprintf('[warn] %s: telem.rover is empty\n', scenName);
        continue;
    end

    % Per-rover calculations
    reached      = false(1,N);
    firstTime    = nan(1,N);
    minGoalDist  = nan(1,N);

    for k = 1:N
        x = telem.rover(k).x;
        y = telem.rover(k).y;

        % Goal point (use last non-NaN record as the "goal")
        gx = x(find(~isnan(x),1,'last'));
        gy = y(find(~isnan(y),1,'last'));
        if isempty(gx) || isempty(gy)
            % Avoid empty
            gx = NaN; gy = NaN;
        end

        % Distance sequence to the goal
        d = hypot(x - gx, y - gy);
        minGoalDist(k) = min(d, [], 'omitnan');

        % Determine if reached
        rMask = (d < reachThresh);
        reached(k) = any(rMask);

        % First arrival time
        if reached(k)
            idx = find(rMask, 1, 'first');
            firstTime(k) = telem.time(idx);
        else
            firstTime(k) = NaN;
        end

        % Collect per-rover record
        events(end+1,:) = {scenName, k, reached(k), firstTime(k), minGoalDist(k)}; 
    end

    % Scenario-level summary
    succ   = sum(reached);
    fail   = N - succ;
    mission_success = succ >= K;

    % Average first arrival time (only for successful rovers)
    avg_time    = mean(firstTime(~isnan(firstTime)));
    avg_mindist = mean(minGoalDist, 'omitnan');
    success_rate= succ/N;

    overview(end+1,:) = {scenName, N, succ, fail, avg_time, avg_mindist, success_rate, mission_success}; 
    fprintf('[%s] reached=%d/%d, avg_time=%.2f s, avg_min_dist=%.3f m, success_rate=%.2f, mission=%d\n', ...
        scenName, succ, N, avg_time, avg_mindist, success_rate, mission_success);
end

% -------- Output CSV --------
if ~isempty(overview)
    T = cell2table(overview, ...
        'VariableNames', {'scenario','total_rovers','success','fail','avg_time','avg_min_dist','success_rate','mission_success'});
    writetable(T, fullfile(stageDir,'analysis_overview.csv'));
    disp(['Summary written: ' fullfile(stageDir,'analysis_overview.csv')]);
else
    T = table();
end

if ~isempty(events)
    E = cell2table(events, 'VariableNames', ev_hdr);
    writetable(E, fullfile(stageDir,'events.csv'));
    disp(['Details written: ' fullfile(stageDir,'events.csv')]);
else
    E = table();
end

% -------- Plotting --------
if ~isempty(T)
    % 1) Success rate
    f1 = figure('Color','w'); 
    bar(categorical(T.scenario), T.success_rate);
    ylim([0,1]); grid on;
    title('Stage3 success rate by scenario');
    ylabel('success rate');
    hold on;
    yline( K/ max(T.total_rovers), '--', sprintf('K=%d/%d',K, max(T.total_rovers)), 'LabelHorizontalAlignment','left');
    hold off;
    saveas(f1, fullfile(stageDir,'fig_success_rate.png'));
    close(f1);

    % 2) Average first arrival time
    f2 = figure('Color','w');
    bar(categorical(T.scenario), T.avg_time);
    grid on; ylabel('time (s)'); title('Stage3 average first arrival time');
    saveas(f2, fullfile(stageDir,'fig_avg_first_time.png'));
    close(f2);

    % 3) Average minimum goal distance
    f3 = figure('Color','w');
    bar(categorical(T.scenario), T.avg_min_dist);
    grid on; ylabel('distance (m)'); title('Stage3 average minimum goal distance');
    saveas(f3, fullfile(stageDir,'fig_avg_mindist.png'));
    close(f3);
end

% -------- Friendly notice --------
if ~isempty(T)
    fprintf('\n== Stage3 analysis completed ==\n');
    fprintf('  Success criterion: at least %d/%d rovers reached (radius threshold %.3f m)\n', K, max(T.total_rovers), reachThresh);
    fprintf('  Output directory: %s\n', stageDir);
else
    fprintf('\n== Stage3 produced no valid statistics (possibly no scenarios or no telem.mat) ==\n');
end
end
