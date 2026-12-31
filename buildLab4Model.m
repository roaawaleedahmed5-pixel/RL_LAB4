function mdl = buildLab4Model(cfg)
% Build an editable Simulink model with explicit signal flow.
mdl = 'lab4Pendulum';
root = fileparts(mfilename('fullpath'));
if bdIsLoaded(mdl)
    close_system(mdl,0);
end
load_system('simulink');
load_system('rllib');
new_system(mdl);
set_param(mdl,'SolverType','Fixed-step','Solver','ode4', ...
    'FixedStep','integrationStep','StopTime','Tf','SignalLogging','on');
ws = get_param(mdl,'ModelWorkspace');
for name = string(fieldnames(cfg.plant)).'
    assignin(ws,name,cfg.plant.(name));
end

obs = rlNumericSpec([3 1]);
obs.Name = 'observations';
act = rlFiniteSetSpec(cfg.torques);
act.Name = 'torque';
assignin(ws,'randomAgent',UniformTorqueAgent(obs,act,cfg.Ts,cfg.seed+1));

block(mdl,'rllib/RL Agent','RL Agent',[115 146 240 264],'Agent','randomAgent');
agentLabel = Simulink.Annotation(mdl,'RL Agent (uniform random policy)');
agentLabel.Position = [115 277 310 294];
block(mdl,'simulink/Discontinuities/Saturation','Torque Saturation',[345 181 405 229], ...
    'UpperLimit','torqueMax','LowerLimit','-torqueMax');
block(mdl,'built-in/SubSystem','Pendulum Dynamics',[520 155 650 254]);
block(mdl,'built-in/SubSystem','Observations',[750 80 890 144]);
block(mdl,'built-in/SubSystem','Reward',[750 228 890 311]);
block(mdl,'simulink/Discrete/Unit Delay','Previous Torque',[525 340 630 385], ...
    'SampleTime','Ts','InitialCondition','0');
block(mdl,'built-in/SubSystem','isdone',[750 363 890 407]);

dynamics([mdl '/Pendulum Dynamics']);
observations([mdl '/Observations']);
reward([mdl '/Reward']);
termination([mdl '/isdone']);

wire(mdl,'RL Agent/1','Torque Saturation/1','commanded torque');
wire(mdl,'Torque Saturation/1','Pendulum Dynamics/1','applied torque');
wire(mdl,'Torque Saturation/1','Previous Torque/1');
wire(mdl,'Pendulum Dynamics/1','Observations/1','theta');
wire(mdl,'Pendulum Dynamics/2','Observations/2','omega');
wire(mdl,'Pendulum Dynamics/1','Reward/1');
wire(mdl,'Pendulum Dynamics/2','Reward/2');
wire(mdl,'Previous Torque/1','Reward/3','previous torque');
wire(mdl,'Observations/1','RL Agent/1','observations');
wire(mdl,'Reward/1','RL Agent/2','reward');
wire(mdl,'isdone/1','RL Agent/3','isdone');

open_system(mdl);
set_param(mdl,'ZoomFactor','FitSystem');
save_system(mdl,fullfile(root,[mdl '.slx']));
end

function dynamics(sys)
block(sys,'built-in/Inport','torque',[30 85 60 99]);
block(sys,'simulink/Math Operations/Sum','Net Torque',[335 77 365 125],'Inputs','++-');
block(sys,'simulink/Math Operations/Gain','Inverse Inertia',[420 82 480 120],'Gain','1/J');
block(sys,'simulink/Continuous/Integrator','Angular Velocity',[535 85 565 115],'InitialCondition','omega0');
block(sys,'simulink/Continuous/Integrator','Angle',[655 85 685 115],'InitialCondition','theta0');
block(sys,'simulink/Math Operations/Trigonometric Function','Sine',[130 192 170 222],'Operator','sin');
block(sys,'simulink/Math Operations/Gain','Gravity',[223 190 290 225],'Gain','m*g*l');
block(sys,'simulink/Math Operations/Gain','Damping',[223 270 290 305],'Gain','c');
block(sys,'built-in/Outport','theta',[797 90 827 104],'Port','1');
block(sys,'built-in/Outport','omega',[797 150 827 164],'Port','2');
wire(sys,'torque/1','Net Torque/1');
wire(sys,'Sine/1','Gravity/1');
wire(sys,'Gravity/1','Net Torque/2');
wire(sys,'Damping/1','Net Torque/3');
wire(sys,'Net Torque/1','Inverse Inertia/1');
wire(sys,'Inverse Inertia/1','Angular Velocity/1');
wire(sys,'Angular Velocity/1','Angle/1');
wire(sys,'Angular Velocity/1','omega/1');
wire(sys,'Angular Velocity/1','Damping/1');
wire(sys,'Angle/1','theta/1');
wire(sys,'Angle/1','Sine/1');
end

function observations(sys)
block(sys,'built-in/Inport','theta',[35 55 65 69],'Port','1');
block(sys,'built-in/Inport','omega',[35 168 65 182],'Port','2');
block(sys,'simulink/Math Operations/Trigonometric Function','Sine',[145 38 185 66],'Operator','sin');
block(sys,'simulink/Math Operations/Trigonometric Function','Cosine',[145 93 185 121],'Operator','cos');
block(sys,'simulink/Signal Routing/Mux','Observation Vector',[265 40 275 180],'Inputs','3');
block(sys,'built-in/Reshape','Column Vector',[330 90 390 129], ...
    'OutputDimensionality','Column vector (2-D)');
block(sys,'built-in/Outport','observations',[460 101 490 115]);
wire(sys,'theta/1','Sine/1');
wire(sys,'theta/1','Cosine/1');
wire(sys,'Sine/1','Observation Vector/1');
wire(sys,'Cosine/1','Observation Vector/2');
wire(sys,'omega/1','Observation Vector/3');
wire(sys,'Observation Vector/1','Column Vector/1');
wire(sys,'Column Vector/1','observations/1');
end

function reward(sys)
block(sys,'built-in/Inport','theta',[30 45 60 59],'Port','1');
block(sys,'built-in/Inport','omega',[30 120 60 134],'Port','2');
block(sys,'built-in/Inport','previousTorque',[30 190 60 204],'Port','3');
block(sys,'simulink/Math Operations/Trigonometric Function','Cosine',[111 38 151 66],'Operator','cos');
block(sys,'built-in/Fcn','Upright Score',[230 30 340 67], ...
    'Expr','(1+u)/2');
block(sys,'built-in/Fcn','Speed Cost',[230 108 340 145], ...
    'Expr','speedWeight*u^2');
block(sys,'built-in/Fcn','Torque Cost',[230 179 340 216], ...
    'Expr','torqueWeight*u^2');
block(sys,'built-in/Fcn','Bonus Fraction',[230 249 340 286], ...
    'Expr','(u-cos(bonusAngle))/(1-cos(bonusAngle))');
block(sys,'simulink/Discontinuities/Saturation','Clamp Bonus',[390 248 435 287], ...
    'UpperLimit','1','LowerLimit','0');
block(sys,'simulink/Math Operations/Gain','Bonus Weight',[490 246 555 289],'Gain','bonusWeight');
block(sys,'simulink/Math Operations/Sum','Total Reward',[635 100 665 185],'Inputs','+--+');
block(sys,'built-in/Outport','reward',[730 136 760 150]);
wire(sys,'theta/1','Cosine/1');
wire(sys,'Cosine/1','Upright Score/1');
wire(sys,'Cosine/1','Bonus Fraction/1');
wire(sys,'omega/1','Speed Cost/1');
wire(sys,'previousTorque/1','Torque Cost/1');
wire(sys,'Upright Score/1','Total Reward/1');
wire(sys,'Speed Cost/1','Total Reward/2');
wire(sys,'Torque Cost/1','Total Reward/3');
wire(sys,'Bonus Fraction/1','Clamp Bonus/1');
wire(sys,'Clamp Bonus/1','Bonus Weight/1');
wire(sys,'Bonus Weight/1','Total Reward/4');
wire(sys,'Total Reward/1','reward/1');
end

function termination(sys)
block(sys,'simulink/Sources/Digital Clock','Sampled Time',[35 38 95 74],'SampleTime','Ts');
block(sys,'simulink/Sources/Constant','Model Time Limit',[35 110 95 146],'Value','Tf');
block(sys,'simulink/Logic and Bit Operations/Relational Operator','Time Limit Reached', ...
    [160 57 220 113],'Operator','>=');
block(sys,'built-in/Outport','isdone',[298 78 328 92]);
wire(sys,'Sampled Time/1','Time Limit Reached/1');
wire(sys,'Model Time Limit/1','Time Limit Reached/2');
wire(sys,'Time Limit Reached/1','isdone/1');
end

function block(sys,source,name,position,varargin)
add_block(source,[sys '/' name],'Position',position,varargin{:});
end

function wire(sys,source,target,name)
line = add_line(sys,source,target,'autorouting','on');
if nargin == 4
    set_param(line,'Name',name);
end
end
