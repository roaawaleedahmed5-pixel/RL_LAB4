function cfg = lab4Config(studentID)
% Personalize the episode length and generate the five shared start angles.
arguments
    studentID (1,1) double {mustBeInteger,mustBePositive} = 2300124
end
cfg.studentID = studentID;
cfg.a = mod(floor(studentID/10),10);
cfg.b = mod(studentID,10);
cfg.seed = mod(studentID,10000);
cfg.N = 200 + 20*cfg.a;
cfg.Ts = 0.05;
cfg.Tf = 20;
cfg.stopTime = min(cfg.N*cfg.Ts,cfg.Tf);
startStream = RandStream('mt19937ar','Seed',cfg.seed);
cfg.startDeg = (10+cfg.b)*(2*rand(startStream,5,1)-1);
cfg.torques = [-2 0 2];

% Point mass at the end of a massless rod, with viscous pivot damping.
p.m = 1;
p.l = 0.5;
p.g = 9.81;
p.J = p.m*p.l^2;
p.c = 0.15;
p.Ts = cfg.Ts;
p.Tf = cfg.Tf;
p.integrationStep = cfg.Ts/10;
p.theta0 = deg2rad(cfg.startDeg(1));
p.omega0 = 0;
p.torqueMax = max(abs(cfg.torques));
p.speedWeight = 0.015;
p.torqueWeight = 0.05;
p.bonusWeight = 0.25;
p.bonusAngle = deg2rad(5);
cfg.plant = p;
end
