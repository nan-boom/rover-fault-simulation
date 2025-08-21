function export_fault_data(outDir, telem, rover, det, residuals)
% Export:
%  - events.csv (ground truth + detection + latency)
%  - summary_metrics.csv (TP/FP/FN/precision/recall/avg_latency)
%  - residuals_rover*.csv (time series)
%  - fmea_template.csv (optional template)

roverCount = numel(rover);

% 1) Ground truth (from injection information)
gt_type = strings(roverCount,1);
gt_time = inf(roverCount,1);
for k = 1:roverCount
    gt_type(k) = string(rover(k).faultTag);      % 'none' | 'motor_fault' | ...
    gt_time(k) = rover(k).faultStartTime;        % Inf = not injected
end

% 2) Detection results (obtained via finalize function)
[detPos, detLabel, detTime] = fault_finalize_detections(det, telem);

% 3) Event-level table
rover_id = (1:roverCount).';
inj_type = gt_type;
inj_time = gt_time;
det_type = detLabel;
det_time = detTime;
det_x    = detPos(:,1); det_y = detPos(:,2); det_z = detPos(:,3);

is_injected   = inj_type~="none" & isfinite(inj_time);
is_detected   = det_type~="";
type_match    = (inj_type=="heading_sensor_bias" & det_type=="heading bias") | ...
                (inj_type=="motor_fault"         & det_type=="motor fault")   | ...
                (inj_type=="left_wheel_friction" & det_type=="wheel_stuck");
latency_s     = det_time - inj_time;
true_positive = is_injected & is_detected;
false_positive= ~is_injected & is_detected;
false_negative= is_injected & ~is_detected;

T_events = table(rover_id, inj_type, inj_time, det_type, det_time, ...
                 det_x, det_y, det_z, is_injected, is_detected, ...
                 type_match, latency_s, true_positive, false_positive, false_negative);
writetable(T_events, fullfile(outDir,'events.csv'));

% 4) Summary metrics
types = ["heading_sensor_bias","motor_fault","left_wheel_friction","none","ALL"];
S = table('Size',[0 9], 'VariableTypes', ...
    {'string','double','double','double','double','double','double','double','double'}, ...
    'VariableNames', {'type','N_injected','N_detected','TP','FP','FN','precision','recall','avg_latency'});

for ty = types
    if ty=="ALL"
        mask_inj = true(size(inj_type));
    else
        mask_inj = (inj_type==ty);
    end
    Ni  = sum(mask_inj);
    TP  = sum(mask_inj & true_positive);
    FN  = sum(mask_inj & ~is_detected);
    FP  = sum(~is_injected & is_detected);  % Global FP

    Nd  = sum(mask_inj & is_detected);
    prec= TP/(TP+FP); if isnan(prec), prec=0; end
    rec = TP/(TP+FN); if isnan(rec),  rec=0;  end
    avgL = mean(latency_s(mask_inj & is_detected),'omitnan');

    S = [S; {ty, Ni, Nd, TP, FP, FN, prec, rec, avgL}];
end
writetable(S, fullfile(outDir,'summary_metrics.csv'));

% 5) Residuals time series
time_col = telem.time(:);
for k = 1:roverCount
    Tk = table(time_col, residuals.head(k,:).', residuals.sperr(k,:).', residuals.effort(k,:).', ...
               telem.rover(k).x(:), telem.rover(k).y(:), telem.rover(k).z(:), ...
        'VariableNames', {'time','r_head','r_speed_err','r_steer_effort','x','y','z'});
    writetable(Tk, fullfile(outDir, sprintf('residuals_rover%d.csv',k)));
end

% 6) FMEA template
fmea = table( ...
    ["Locomotion control"; "Heading sensing"; "Wheel actuation"], ...
    ["motor fault"; "heading bias"; "wheel_stuck"], ...
    ["Reduced speed/track error"; "Course deviation"; "Mobility loss/overcurrent"], ...
    ["Actuator degradation"; "Sensor bias"; "Friction/obstacle"], ...
    ["PID+LOS tracking"; "Bias monitor (r_head)"; "Velocity/Effort monitors"], ...
    ["Rules (speed err, effort)"; "r_head window"; "speed+effort"], ...
    NaN(3,1), NaN(3,1), NaN(3,1), NaN(3,1), ...
    'VariableNames', {'Function','FailureMode','Effect','Cause','CurrentControls','DetectionMethod','S','O','D','RPN'});
writetable(fmea, fullfile(outDir,'fmea_template.csv'));
end
