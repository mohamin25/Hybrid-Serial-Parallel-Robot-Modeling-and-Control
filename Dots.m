N  = 1000;
T  = 10;
x0 = -0.42;
z0 =  0.278;

x_min = -0.53;  x_max = 0.23;
z_min = -0.33;  z_max = 0.43;

[t1, x_pts1, z_pts1,deg1, params1,y_pts1] = gen_circle_xz_points(N,T,x0,z0,x_min,x_max,z_min,z_max);


function [t, x_pts, z_pts,deg, params,y_pts] = gen_circle_xz_points(N, T, x0, z0, x_min, x_max, z_min, z_max)


    if N < 2
        N = 2;
    end

    % --- frequency ---
    w = 2*pi / T;

    % --- amplitude/offset from desired min/max (yellow curve) ---
    Ax = (x_max - x_min)/2;
    Cx = (x_max + x_min)/2;

    Az = (z_max - z_min)/2;
    Cz = (z_max + z_min)/2;

    % Safety (avoid division by zero)
    if Ax <= 0 || Az <= 0
        error('Ax and Az must be positive. Check your min/max inputs.');
    end


    c = (x0 - Cx)/Ax;
    s = (z0 - Cz)/Az;

    % clamp to [-1,1] to avoid numerical issues
    c = max(-1, min(1, c));
    s = max(-1, min(1, s));

    theta0 = atan2(s, c);

    
    t = linspace(0, T, N+1);
    t(end) = [];

    % --- generate points ---
    theta = theta0 + w*t;
    x_pts = Cx + Ax*cos(theta);
    z_pts = Cz + Az*sin(theta);
    deg = -10*sin(theta);
    t_step = 0.2;
    tau = 2;
    y0 = -0.4;
    y1 = -0.48;
    s = 0.5*(1 + tanh((t - t_step)/tau));  
    y_pts = y0 + (y1 - y0)*s;

    % optional output params
    params = struct('Ax',Ax,'Cx',Cx,'Az',Az,'Cz',Cz,'theta0',theta0,'w',w);
end


T  = 10;           % seconds (1 minute)
N  = 1000;           % number of points
x0 = -0.42;        % initial x
z0 =  0.278;        % initial z

t = linspace(0, T, N);              % 50 time stamps from 0..60
r = sqrt(x0^2 + z0^2);

% circle radius
theta0 = atan2(z0, x0);             % start angle

theta = theta0 + 2*pi*(t/T);        % one full revolution in 60s

x_pts = r*cos(theta);
z_pts = r*sin(theta);
deg = -5*sin(theta);
deg2 = 10*cos(theta);



modelName = 'StewartArmModel'; 
N_MC = 1000;
Tsim = 10;
Ts   = 0.01;

ex_max = zeros(N_MC,1);
ey_max = zeros(N_MC,1);
ez_max = zeros(N_MC,1);

ex_rms = zeros(N_MC,1);
ey_rms = zeros(N_MC,1);
ez_rms = zeros(N_MC,1);

for i = 1:100

    % -------------------------------
    % -------------------------------
    t = (0:Ts:Tsim).';
    t(end) = [];   

    wind_x = 5 * randn(size(t)) ;     
    wind_y = 0 * randn(size(t));
    wind_z = 0 * randn(size(t));
    wind_x = max(min(wind_x, 8), -8);  

    wind_xx= timeseries(wind_x, t);
    wind_force = timeseries([wind_x, wind_y, wind_z], t);

    % -------------------------------
    % -------------------------------
    simOut = sim(platformsimple222, ...
        'StopTime', num2str(Tsim), ...
        'SrcWorkspace', 'current', ...
        'FastRestart', 'on');

    % -------------------------------
    % -------------------------------
    E = simOut.e_xyz.Data;   % Nx3 : [ex ey ez]
    ex = E(:,1); ey = E(:,2); ez = E(:,3);

    ex_max(i) = max(abs(ex));
    ey_max(i) = max(abs(ey));
    ez_max(i) = max(abs(ez));

    ex_rms(i) = sqrt(mean(ex.^2));
    ey_rms(i) = sqrt(mean(ey.^2));
    ez_rms(i) = sqrt(mean(ez.^2));

    fprintf('Run %d/%d | max(|ex|)=%.3f max(|ey|)=%.3f max(|ez|)=%.3f\n', ...
        i, N_MC, ex_max(i), ey_max(i), ez_max(i));
end

% -------------------------------
% -------------------------------
fprintf('\n===== Monte Carlo Summary (Max Abs Error) =====\n');
fprintf('ex: mean=%.3f  std=%.3f  worst=%.3f\n', mean(ex_max), std(ex_max), max(ex_max));
fprintf('ey: mean=%.3f  std=%.3f  worst=%.3f\n', mean(ey_max), std(ey_max), max(ey_max));
fprintf('ez: mean=%.3f  std=%.3f  worst=%.3f\n', mean(ez_max), std(ez_max), max(ez_max));

fprintf('\n===== Monte Carlo Summary (RMS Error) =====\n');
fprintf('ex: mean=%.3f  std=%.3f  worst=%.3f\n', mean(ex_rms), std(ex_rms), max(ex_rms));
fprintf('ey: mean=%.3f  std=%.3f  worst=%.3f\n', mean(ey_rms), std(ey_rms), max(ey_rms));
fprintf('ez: mean=%.3f  std=%.3f  worst=%.3f\n', mean(ez_rms), std(ez_rms), max(ez_rms));
% -------------------------------
% خلاصه آماری
summary = table;
summary.Metric = ["max_abs"; "rms"];

summary.ex_mean  = [mean(ex_max); mean(ex_rms)];
summary.ex_std   = [std(ex_max);  std(ex_rms)];
summary.ex_worst = [max(ex_max);  max(ex_rms)];

summary.ey_mean  = [mean(ey_max); mean(ey_rms)];
summary.ey_std   = [std(ey_max);  std(ey_rms)];
summary.ey_worst = [max(ey_max);  max(ey_rms)];

summary.ez_mean  = [mean(ez_max); mean(ez_rms)];
summary.ez_std   = [std(ez_max);  std(ez_rms)];
summary.ez_worst = [max(ez_max);  max(ez_rms)];


