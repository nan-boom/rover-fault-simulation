function run_all_stages()
% Enhanced batch script:
%   - baseline
%   - stage1: parameter sweep for 3 single-fault types
%   - stage2: same fault, scaling number of rovers
%   - stage3: mixed faults, multiple random seeds
%
% Results are output into out/<stage>/ (handled inside simulate_with_faults)

fprintf('\n== [0] BASELINE ==========================\n');
simulate_with_faults('baseline', struct('rovers',[],'tag','none'));

%% ==========  STAGE 1: Three single-fault types + parameter sweep  ==========

rng(1); 

% 1) Sensor bias (sweep different bias angles)

% bias_set = [2 5 8 12];   % deg
% for b = bias_set
%     scen = sprintf('stage1/sensor_bias_%dd', b);
%     fprintf('[STAGE1] heading_sensor_bias = %d deg\n', b);
%     simulate_with_faults(scen, struct( ...
%         'rovers',    [2 4 5], ...
%         'tag',       'heading_sensor_bias', ...
%         'startTime', randi([5 25],1,3), ...   % random start times
%         'params',    struct('bias_deg', b) ... 
%         ));
% end

% 2) Motor fault (sweep different scaling factors)
% motor_scale_set = [0.5 0.3 0.1];   
% for s = motor_scale_set
%     scen = sprintf('stage1/motor_scale_%.1f', s);
%     fprintf('[STAGE1] motor_scale = %.1f (pattern [%.1f 1 %.1f 1 %.1f 1])\n', s, s, s, s);
%     simulate_with_faults(scen, struct( ...
%         'rovers',    [1 3 5], ...
%         'tag',       'motor_fault', ...
%         'startTime', randi([5 25],1,3), ...
%         'params',    struct('motor_scale',[s 1 s 1 s 1]) ...
%     ));
% end

% 3) Left-wheel friction (two levels for clearer contrast)
% mu_set = [10 40];     
% for mu = mu_set
%     scen = sprintf('stage1/left_friction_mu_%g', mu);
%     fprintf('[STAGE1] left_wheel_friction mu = %g\n', mu);
%     simulate_with_faults(scen, struct( ...
%         'rovers',    [1 2 3], ...
%         'tag',       'left_wheel_friction', ...
%         'startTime', randi([5 25],1,3), ...
%         'params',    struct('mu', mu) ...
%     ));
% end

%% ==========  STAGE 2: Same fault, scaling number of rovers (3→5) ==========
% Using "heading sensor bias", fixed bias = 8°
% fprintf('\n== [STAGE2] SAME FAULT, COUNT = 3..5 with NOISE =====\n');
% 
% for n = 3:5
%     scen = sprintf('stage2/heading_sensor_%d_with_noise', n);
%     fprintf('[STAGE2] heading_sensor_bias count = %d\n', n);
% 
%     % Measurement noise
%     noise = struct('sigma_heading_deg', 1.0, ...   % heading sensor noise (°)
%                    'sigma_pos_m',      0.05);      % position measurement noise (m)
% 
%     simulate_with_faults(scen, struct( ...
%         'rovers',     1:n, ...                      % rovers 1..n
%         'tag',        'heading_sensor_bias', ...
%         'startTime',  5, ...                        % all triggered at t=5s
%         'params',     struct('bias_deg', 8), ...    % bias = 8°
%         'noise',      noise ...                     % add noise
%     ));
% end


%% ==========  STAGE 3: Mixed faults + multiple random seeds + noise ==========
% Goal: make differences more obvious (for statistics / FMEA / FTA)
fprintf('\n== [STAGE3] MIXED FAULTS + SEEDS + NOISE =========\n');
SEEDS_STAGE3      = 1:10;        % Stage3 multiple random seeds
%NOISE_STAGE2      = struct('sigma_heading_deg',1.0,'sigma_pos_m',0.05);
NOISE_STAGE3      = struct('sigma_heading_deg',1.0,'sigma_pos_m',0.05);
for s = SEEDS_STAGE3
    rng(s);   % different randomness for each seed
    scen = sprintf('stage3/mixed_seed_%02d', s);
    fprintf('[STAGE3] MIXED faults, seed = %d  (with noise)\n', s);

    % ----- Mixed faults: array of struct configs -----
    faultMix = [ ...
       
        struct('rovers',[1 2], 'tag','motor_fault', ...
               'startTime', randi([5 25],1,2), ...
               'params',   struct('motor_scale', [0.5 1 0.5 1 0.5 1]), ...
               'noise',    NOISE_STAGE3), ...
  
        struct('rovers',3, 'tag','left_wheel_friction', ...
               'startTime', randi([5 25],1,1), ...
               'params',   struct('mu', 10), ...
               'noise',    NOISE_STAGE3), ...
        
        struct('rovers',4, 'tag','heading_sensor_bias', ...
               'startTime', randi([5 25],1,1), ...
               'params',   struct('bias_deg', 12), ...
               'noise',    NOISE_STAGE3) ...
    ];
    simulate_with_faults(scen, faultMix);
end


fprintf('\nAll stages completed. Results are in out/ directory.\n');
end
