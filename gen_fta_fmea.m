function [Tfta, Tfmea] = gen_fta_fmea(stageDir, scenario)
% stageDir: e.g., out/stage1
% scenario: 'motor_fault' | 'heading_sensor_bias' | 'wheel_stuckL'

if nargin<1||isempty(stageDir), stageDir = fullfile(pwd,'out','stage1'); end
if nargin<2||isempty(scenario), scenario = 'motor_fault'; end

detFile = fullfile(stageDir, scenario, sprintf('detections_%s.csv',scenario));
if ~exist(detFile,'file'), error('Detection file not found: %s', detFile); end
R = readtable(detFile);

% --- FTA (very light) ---
% Top event: E1 mission failure; E2 heading anomaly (psi_flag); 
% E3 speed anomaly (v_flag); E4 yaw-rate anomaly (r_flag)
% Here we approximate event frequency using detection flags
Tfta = table;
Tfta.Node   = ["TOP"; "E2"; "E3"; "E4"];
Tfta.Type   = ["OR";  "BASIC"; "BASIC"; "BASIC"];
Tfta.Def    = ["Mission Failure"; "Heading anomaly"; "Speed anomaly"; "Yaw-rate anomaly"];
Tfta.Count  = [sum(R.psi_flag|R.v_flag|R.r_flag); sum(R.psi_flag); sum(R.v_flag); sum(R.r_flag)];
writetable(Tfta, fullfile(stageDir, scenario, sprintf('fta_%s.csv',scenario)));

% --- FMEA ---
% Three fixed failure modes, with Detection filled using current scenario results
modes = ["motor_fault","heading_sensor_bias","wheel_stuckL"]';
Effects = ["Reduced traction / slower accel"; ...
           "Persistent heading bias"; ...
           "Asymmetric drag, turning tendency"]';
DetectSig = ["|Δv|, |Δr|"; "|Δψ| (unwrapped), |Δr|"; "|Δr|, small |Δv|"]';
Severity   = [3; 3; 3];  % 1~5 rough placeholder, can be adjusted in the report
Occurrence = [2; 2; 2];  % placeholder
Detection  = [mean(R.v_flag|R.r_flag); mean(R.psi_flag); mean(R.r_flag)]; % 0~1
Tfmea = table(modes, Effects, DetectSig, Severity, Occurrence, Detection, ...
    'VariableNames',{'FailureMode','Effects','DetectionSignals','Severity','Occurrence','Detection'});
writetable(Tfmea, fullfile(stageDir, scenario, sprintf('fmea_%s.csv',scenario)));

fprintf('[fta/fmea] written in %s\n', fullfile(stageDir, scenario));
end
