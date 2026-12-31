function summary = runLab4()
% Rebuild the model, run the five episodes and export the report evidence.
root = fileparts(mfilename('fullpath'));
out = fullfile(root,'results');
if ~isfolder(out)
    mkdir(out);
end
cfg = lab4Config;
mdl = buildLab4Model(cfg);
workspace = get_param(mdl,'ModelWorkspace');
agent = getVariable(workspace,'randomAgent');
env = rlSimulinkEnv(mdl,[mdl '/RL Agent'],getObservationInfo(agent),getActionInfo(agent));
env.ResetFcn = @(in) setVariable(in,'theta0',deg2rad(cfg.startDeg(1)),'Workspace',mdl);
env.UseFastRestart = 'off';
options = rlSimulationOptions('MaxSteps',cfg.N);

for k = 1:numel(cfg.startDeg)
    fprintf('Running episode %d of %d (start %+.4f deg)\n',k,numel(cfg.startDeg),cfg.startDeg(k));
    % Assign the chosen seeded angle through SimulationInput for this run.
    env.ResetFcn = @(in) setVariable(in,'theta0',deg2rad(cfg.startDeg(k)),'Workspace',mdl);
    experience = sim(env,agent,options);
    [episodes{k},checks(k,:)] = episodeTable(experience,cfg,k); %#ok<AGROW>
end
samples = vertcat(episodes{:});
summary = cell2table(num2cell(checks),'VariableNames',{'Episode','StartAngle_deg','Steps', ...
    'Return','FirstFall_s','MaxReward','MaxRewardTime_s','MinReward','MinRewardTime_s', ...
    'Minus2Count','ZeroCount','Plus2Count'});
disp(summary);
writetable(samples,fullfile(out,'samples.csv'));
writetable(summary,fullfile(out,'episode_summary.csv'));
save(fullfile(out,'lab4_results.mat'),'cfg','samples','summary');

plotEpisodes(samples,out);
animatePendulum(episodes{1},cfg.plant.l,out);
exportModel(mdl,out);
end

function [episode,checks] = episodeTable(experience,cfg,k)
observation = experience.Observation.observations;
action = experience.Action.torque;
reward = experience.Reward;
tObs = observation.Time(:);
tAct = action.Time(:);
tReward = reward.Time(:);
obs = reshape(observation.Data,3,[]).';
u = action.Data(:);
r = reward.Data(:);
steps = numel(u);
tol = 1e-8;
assert(steps == cfg.N,'An episode ended before reaching the required step count.');
assert(size(obs,1) == steps+1,'Expected an initial state and one state per transition.');
% The toolbox indexes reward by the transition start; plot it at arrival.
assert(numel(r) == steps && all(abs(tReward-tObs(1:end-1))<tol), ...
    'Reward timestamps do not match the toolbox transition indices.');
tReward = tObs(2:end);
assert(all(abs(tAct-tObs(1:end-1))<tol),'Action timestamps do not match transition departures.');
assert(all(abs(tObs-(0:cfg.N)'*cfg.Ts)<tol),'Unexpected sampling interval.');
assert(abs(tObs(end)-cfg.stopTime)<tol,'Unexpected episode duration.');

s = obs(:,1);
c = obs(:,2);
omega = obs(:,3);
angle = atan2(s,c);
assert(abs(rad2deg(angle(1))-cfg.startDeg(k))<tol && abs(omega(1))<tol, ...
    'Reset did not install the required initial state.');
assert(all(abs(s.^2+c.^2-1)<tol) && all(ismember(u,cfg.torques)), ...
    'Observed angle pair or torque alphabet is invalid.');

p = cfg.plant;
bonus = max(0,min(1,(c(2:end)-cos(p.bonusAngle))/(1-cos(p.bonusAngle))));
expected = (1+c(2:end))/2 - p.speedWeight*omega(2:end).^2 ...
    - p.torqueWeight*u.^2 + p.bonusWeight*bonus;
assert(all(abs(r-expected)<tol),'Model reward differs from the documented formula.');
assert(all(r<=1+p.bonusWeight+tol),'Reward exceeded its theoretical maximum.');

episode = table(repmat(k,steps+1,1),(0:steps)',tObs,s,c,omega,rad2deg(angle), ...
    [u; NaN],[NaN; r],'VariableNames',{'Episode','StateIndex','Time_s', ...
    'SinTheta','CosTheta','Omega_rad_s','Theta_deg','Action_Nm','Reward'});
firstFall = find(abs(angle)>pi/2,1);
fallTime = NaN;
if ~isempty(firstFall)
    fallTime = tObs(firstFall);
end
[highest,iHigh] = max(r);
[lowest,iLow] = min(r);
checks = [k cfg.startDeg(k) steps sum(r) fallTime highest tReward(iHigh) ...
    lowest tReward(iLow) sum(u==-2) sum(u==0) sum(u==2)];
end

function plotEpisodes(samples,out)
signals = {
    'Reward','Reward','reward'
    'SinTheta','sin(θ)','sin_theta'
    'CosTheta','cos(θ)','cos_theta'
    'Omega_rad_s','Angular velocity (rad/s)','angular_velocity'
    'Theta_deg','Wrapped angle (°)','wrapped_angle'
    'Action_Nm','Commanded torque (N·m)','action'};
colors = [0.03 0.31 0.62; 0.78 0.27 0.07; 0.02 0.50 0.39; ...
    0.55 0.27 0.70; 0.49 0.39 0.01];
for j = 1:size(signals,1)
    fig = figure('Visible','off','Color','white','Position',[60 60 1050 440]);
    ax = axes(fig);
    hold(ax,'on');
    for k = 1:5
        rows = samples(samples.Episode==k,:);
        label = sprintf('E%d  (%+.2f°)',k,rows.Theta_deg(1));
        values = rows.(signals{j,1});
        if strcmp(signals{j,1},'Action_Nm')
            values(end) = values(end-1);
            stairs(ax,rows.Time_s,values,'LineWidth',0.85,'Color',colors(k,:), ...
                'DisplayName',label);
        else
            plot(ax,rows.Time_s,values,'LineWidth',1.25,'Color',colors(k,:), ...
                'DisplayName',label);
        end
    end
    xlabel(ax,'Time (s)');
    ylabel(ax,signals{j,2});
    title(ax,signals{j,2});
    if strcmp(signals{j,1},'Action_Nm')
        yticks(ax,[-2 0 2]);
        ylim(ax,[-2.5 2.5]);
    end
    grid(ax,'on');
    box(ax,'on');
    legend(ax,'Location','southoutside','Orientation','horizontal');
    exportgraphics(fig,fullfile(out,[signals{j,3} '.png']),'Resolution',160);
    close(fig);
end
end

function exportModel(mdl,out)
print(['-s' mdl],'-dpng','-r160',fullfile(out,'simulink_model.png'));
print(['-s' mdl '/Pendulum Dynamics'],'-dpng','-r160',fullfile(out,'simulink_dynamics.png'));
end
