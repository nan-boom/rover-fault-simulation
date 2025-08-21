function run_detection_stats(N, jitter, outSummaryCsv, outDetailCsv)
% Batch run stage1-type faults and compute detection rates
%
% Usage:
%   run_detection_stats(10, 0.0, "out/stage1_detection_rates.csv");
%   run_detection_stats(10, 0.0)   % fixed trigger times, run 10 times
%
% Parameters:
%   N             : number of iterations (default = 30)
%   jitter        : trigger time jitter amplitude (seconds). 
%                   Actual injection time = preset ± jitter*rand (default = 0.5).
%                   If set to 0, trigger times are fixed.
%   outSummaryCsv : summary output file (mean/std; default "out/stage1_detection_rates.csv")
%   outDetailCsv  : detail output file (default "out/stage1_detection_details.csv")

% -------------------- Default parameters --------------------
if nargin < 1 || isempty(N),       N = 30;             end
if nargin < 2 || isempty(jitter),  jitter = 0.5;       end
if nargin < 3 || isempty(outSummaryCsv)
    outSummaryCsv = "out/stage1_detection_rates.csv";
end
if nargin < 4 || isempty(outDetailCsv)
    outDetailCsv = "out/stage1_detection_details.csv";
end

% Ensure output directories exist
ensureDir(fileparts(char(outSummaryCsv)));
ensureDir(fileparts(char(outDetailCsv)));

% Random seed (for reproducibility, can also fix seed if needed)
rng('shuffle');

% -------------------- Stage1 configuration (same as run_all_stages) --------------------
cfgMotor   = struct( ...
    'stage',     "stage1/motor_x3", ...
    'rovers',    [1 3 5], ...
    'tag',       'motor_fault', ...
    'baseTime',  [8 12 16], ...
    'params',    struct('motor_scale',[0.5 1 0.5 1 0.5 1]) );

cfgSensor  = struct( ...
    'stage',     "stage1/sensor_x3", ...
    'rovers',    [2 4 5], ...
    'tag',       'heading_sensor_bias', ...
    'baseTime',  [10 14 18], ...
    'params',    struct('bias_deg',5) );

cfgFric    = struct( ...
    'stage',     "stage1/friction_x3", ...
    'rovers',    [1 2 3], ...
    'tag',       'left_wheel_friction', ...
    'baseTime',  [9 13 17], ...
    'params',    struct('mu',2.0) );

scenes = [cfgMotor; cfgSensor; cfgFric];

% -------------------- Statistic buffers --------------------
% Detection rate per category, per iteration
rate_motor   = nan(N,1);
rate_sensor  = nan(N,1);
rate_fric    = nan(N,1);
rate_overall = nan(N,1);

% Detail log buffer
detailCols = {'iter','stage','inj_type','rover_id','inj_time','is_detected', ...
              'det_type','det_time','latency_s','type_match','success'};
detailData = cell(0, numel(detailCols));

% -------------------- Main loop --------------------
fprintf('== Running detection stats: N=%d, jitter=%.3f s ==\n', N, jitter);
for k = 1:N
    fprintf('\n---- Iteration %d/%d ----\n', k, N);

    % Counters for this iteration
    suc_motor = 0; tot_motor = 0;
    suc_sensor= 0; tot_sensor= 0;
    suc_fric  = 0; tot_fric  = 0;

    for s = 1:numel(scenes)
        S = scenes(s);

        % Injection time = base time ± jitter
        if jitter > 0
            j = (2*rand(size(S.baseTime))-1) * jitter;
        else
            j = zeros(size(S.baseTime));
        end
        startTime = max(0.05, S.baseTime + j);  % clamp to ≥ 0.05s

        % Run simulation
        faultSpec = struct('rovers', S.rovers, 'tag', S.tag, ...
                           'startTime', startTime, 'params', S.params);
        simulate_with_faults(S.stage, faultSpec);

        % Read event log
        evtPath = fullfile("out", S.stage, "events.csv");
        if ~isfile(evtPath)
            warning('events.csv not found: %s. Skip this scene.', evtPath);
            continue;
        end
        T = readtable(evtPath);

        % Column name compatibility
        col = @(name) find(strcmpi(T.Properties.VariableNames, name),1);
        c_isinj  = col('is_injected');   if isempty(c_isinj),  c_isinj = col('isinjectd'); end
        c_det    = col('is_detected');   if isempty(c_det),    error('events.csv missing is_detected'); end
        c_match  = col('type_match');    % optional
        c_injtp  = col('inj_type');      if isempty(c_injtp),  error('events.csv missing inj_type'); end
        c_dettp  = col('det_type');      % optional
        c_lat    = col('latency_s');     % optional
        c_rover  = col('rover_id');      if isempty(c_rover), error('events.csv missing rover_id'); end
        c_injt   = col('inj_time');      if isempty(c_injt),  c_injt = col('injtime'); end
        c_dett   = col('det_time');      % optional

        % Only keep injected records
        if isempty(c_isinj), rows = true(height(T),1); else, rows = T{:,c_isinj}==1; end
        X = T(rows,:);

        % Success = detected AND (type_match true OR strings equal)
        isDet = logical(X{:,c_det});
        if ~isempty(c_match)
            isMatch = logical(X{:,c_match});
        else
            if ~isempty(c_dettp)
                isMatch = strcmpi(string(X{:,c_dettp}), string(X{:,c_injtp}));
            else
                isMatch = true(height(X),1); % if no det_type, only check detection
            end
        end
        success = isDet & isMatch;

        % Extract values
        injType = string(X{:,c_injtp});
        lat     = iff(~isempty(c_lat),  X{:,c_lat},  nan(height(X),1));
        dettp   = iff(~isempty(c_dettp), string(X{:,c_dettp}), repmat("",height(X),1));
        dett    = iff(~isempty(c_dett),  X{:,c_dett}, nan(height(X),1));
        rover   = X{:,c_rover};
        injt    = X{:,c_injt};

        % Per-rover record
        for r = 1:height(X)
            it = injType(r);
            switch char(it)
                case 'motor_fault'
                    tot_motor = tot_motor + 1;  suc_motor = suc_motor + success(r);
                case 'heading_sensor_bias'
                    tot_sensor = tot_sensor + 1; suc_sensor = suc_sensor + success(r);
                case 'left_wheel_friction'
                    tot_fric = tot_fric + 1;     suc_fric = suc_fric + success(r);
            end

            detailData(end+1,:) = { ...
               k, char(S.stage), char(it), rover(r), injt(r), isDet(r), ...
               char(dettp(r)), dett(r), lat(r), iff(~isempty(c_match), isMatch(r), NaN), success(r) ...
            };
        end
    end

    % Detection rate this iteration (per type & overall)
    rate_motor(k)   = safeRate(suc_motor,  tot_motor);
    rate_sensor(k)  = safeRate(suc_sensor, tot_sensor);
    rate_fric(k)    = safeRate(suc_fric,   tot_fric);

    suc_all = nansum([suc_motor, suc_sensor, suc_fric]);
    tot_all = nansum([tot_motor, tot_sensor, tot_fric]);
    rate_overall(k) = safeRate(suc_all, tot_all);

    fprintf('Iter %d: motor=%.2f  sensor=%.2f  friction=%.2f  overall=%.2f\n', ...
        k, rate_motor(k), rate_sensor(k), rate_fric(k), rate_overall(k));
end

% -------------------- Write detail table --------------------
detailTbl = cell2table(detailData, 'VariableNames', detailCols);
writetable(detailTbl, char(outDetailCsv));
fprintf('\n[OK] Detail saved: %s  (rows=%d)\n', outDetailCsv, height(detailTbl));

% -------------------- Write summary (mean/std) --------------------
summary = table( ...
    mean(rate_motor,   'omitnan'), std(rate_motor,   'omitnan'), ...
    mean(rate_sensor,  'omitnan'), std(rate_sensor,  'omitnan'), ...
    mean(rate_fric,    'omitnan'), std(rate_fric,    'omitnan'), ...
    mean(rate_overall, 'omitnan'), std(rate_overall, 'omitnan'), ...
    'VariableNames', {'motor_mean','motor_std','sensor_mean','sensor_std', ...
                      'friction_mean','friction_std','overall_mean','overall_std'});

writetable(summary, char(outSummaryCsv));
fprintf('[OK] Summary saved: %s\n', outSummaryCsv);
disp(summary);

end % function


% ====== Utilities ======
function ensureDir(d)
if ~isempty(d) && ~isfolder(d), mkdir(d); end
end

function y = safeRate(suc, tot)
if tot > 0, y = suc/tot; else, y = NaN; end
end

function y = iff(cond, a, b)
% Utility for handling possibly missing columns in tables
if cond, y = a; else, y = b; end
end
