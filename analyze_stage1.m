function analyze_stage1(stageDir)
if nargin<1, stageDir='out/stage1'; end
S = dir(stageDir); S = S([S.isdir]); S = S(~ismember({S.name},{'.','..'}));
th = 0.2;

overview = [];   % One row per scenario
for s = 1:numel(S)
    scenName = S(s).name;
    telemFile = fullfile(stageDir,scenName,'telem.mat');
    if ~exist(telemFile,'file'), continue; end
    load(telemFile,'telem'); N = numel(telem.rover);

    reached=false(1,N); first_time=nan(1,N); min_dist=nan(1,N);
    for k=1:N
        x=telem.rover(k).x; y=telem.rover(k).y;
        goal=[x(find(~isnan(x),1,'last')) y(find(~isnan(y),1,'last'))];
        d=hypot(x-goal(1),y-goal(2)); min_dist(k)=min(d);
        idx=find(d<th,1,'first'); if ~isempty(idx), reached(k)=true; first_time(k)=telem.time(idx); end
    end

    % Save per-rover results
    T = table((1:N).', reached.', first_time.', min_dist.', ...
        'VariableNames',{'rover','reached','first_time_s','min_goal_dist_m'});
    writetable(T, fullfile(stageDir,scenName,'per_rover.csv'));

    % Scenario summary
    scen_row = {scenName, N, sum(reached), N-sum(reached), ...
                mean(first_time(~isnan(first_time))), mean(min_dist)};
    overview = [overview; scen_row]; 
end

OT = cell2table(overview, 'VariableNames', ...
    {'scenario','total_rovers','success','fail','avg_time','avg_min_dist'});
writetable(OT, fullfile(stageDir,'analysis_overview.csv'));

% Visualization (three simple figures)
figure('Name','Stage1 success rate'); clf
bar(categorical(OT.scenario), OT.success./OT.total_rovers); ylim([0 1]);
ylabel('success rate'); yline(3/5,'--','K=3/5'); title('Stage1 success rate by scenario');

figure('Name','Stage1 avg first arrival'); clf
bar(categorical(OT.scenario), OT.avg_time); ylabel('time (s)'); title('Stage1 average first arrival time');

figure('Name','Stage1 avg min goal dist'); clf
bar(categorical(OT.scenario), OT.avg_min_dist); ylabel('distance (m)'); title('Stage1 average minimum goal distance');
disp('Generated: analysis_overview.csv + 3 figures');
end
