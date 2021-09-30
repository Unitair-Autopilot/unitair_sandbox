traj = readmatrix('bld/traj.csv');
traj = traj(1:end-1,:);
[n, ~] = size(traj);

times = traj(:,1);
timestep = mean(diff(times));

references = traj(:,2:4);
states = traj(:,5:14);
controls = traj(:,15:18);

a = cell(1,n);
b = cell(1,n);
c = cell(1,n);
d = cell(1,n);
for t = 1 : n
    a{t} = reshape(traj(t,19:19+9*9-1), 9, 9)';
    b{t} = reshape(traj(t,19+9*9:19+9*9+9*4-1), 4, 9)';
    c{t} = eye(9);
    d{t} = zeros(9,4);
end

lft_original = Ulft(a, b, c, d, DeltaDelayZ(9, timestep), 'horizon_period', [n-1, 1]);

%%
u = [ones(1, n); zeros(3, n)];
y = simulate(lft_original, u);
figure
plot(y(1:3, :)')
legend('x', 'y', 'z')

%%
lft_reach = generateReachabilityLft(lft_original, n-1);
lft_reach.c{n} = blkdiag(zeros(2), eye(1), zeros(6));
lft_reach = lft_reach.addDisturbance({DisturbanceTimeWindow('dist', {[2; 3; 4]}, n, [n,1])});
disp(lft_reach);
options = AnalysisOptions('init_cond_states', logical([0, 0, 0, 0, 0, 0, 1, 1, 1]),...
                          'init_cond_ellipse', eye(3)/10);
options = AnalysisOptions();
result = iqcAnalysis(lft_reach, 'analysis_options', options)
% ||y(t)||^2 <= performance^2 * ||d||^2 + state_amplification^2

%%
% Now we're going to use s-taliro to try and find a worst-case trajectory
curr_dir = pwd;
cd('~/s-taliro')
setup_staliro('skip_mex')
addpath('iqcToolbox')
cd(curr_dir)
%%
% Setup s-taliro problem
blackbox_model_wc = staliro_blackbox;
blackbox_model_wc.model_fcnptr = buildBlackBoxPointerWorstCase(lft_reach, options);
init_cond_wc = []; % no initial conditions
input_range_wc = [-ones(4, 1), ones(4, 1)];
input_range_wc = [-1, 1;
                   0, 0;
                   0, 0;
                   0, 0]; % 4 signals, the first can be in [-1, 1], the rest are 0
cp_array_wc = n * ones(1, 4); % n "control points" where the signal can be defined, for all four signals

phi_wc = '[] upper'; % LTL formula
preds_wc(1).str  = 'upper'; % defining the inequality 'upper': A * x <= b
preds_wc(1).A    = diag([0, 0, 1,...
                         0, 0, 0,...
                         0, 0, 0]);
preds_wc(1).b    = 0.5 * [0; 0; 1;
                          0; 0; 0;
                          0; 0; 0];
total_sim_time_wc = (n - 1) * timestep;
opt_wc = staliro_options;
opt_wc.SampTime = timestep;
opt_wc.optim_params.n_tests = 500;

tic
[stal2_results, history, opt_wc] = staliro(blackbox_model_wc,...
                                          init_cond_wc,...
                                          input_range_wc,...
                                          cp_array_wc,...
                                          phi_wc,...
                                          preds_wc,...
                                          total_sim_time_wc,...
                                          opt_wc);
elapsed = toc
%%
% Plot s-taliro results
worst_run = stal2_results.optRobIndex;
[t_worst, x_worst, y_worst, input_worst] = ...
    SimulateModel(blackbox_model_wc, init_cond_wc, input_range_wc, cp_array_wc,...
                   stal2_results.run(worst_run).bestSample, total_sim_time_wc, opt_wc);
max(y_worst)
want_constant = false;
if want_constant
    input_worst(:, 2:end) = [ones(n, 1), zeros(n, 3)];
else
    input_worst(:, 2:end) = input_worst(:, 2:end) * sqrt(200) / ...
                            sqrt(trace(input_worst(:, 2:end)' * input_worst(:, 2:end)));
end
y_worst = simulate(lft_original, input_worst(:, 2:end)', t_worst')';
figure
plot(t_worst, input_worst(:, 2) ,'b*-')
hold on
plot(t_worst, y_worst(:, 3), 'r*-')
legend('input', 'output')
%%
% Solve with simple fmincon
fmin_func = buildFMinFuncWorstCaseReach(lft_reach);
lb = [-ones(1, n); zeros(3, n)];
ub = [ones(1, n); zeros(3, n)];
opts = optimoptions('fmincon', 'MaxFunctionEvaluations', 1e4, 'Display', 'iter');
[input_worst2, obj] = fmincon(fmin_func, [ones(1, n); zeros(3, n)], [], [], [], [], lb, ub, [], opts);
%%
% Plot fmincon results
y_worst2 = simulate(lft_original, input_worst2);
figure
plot(t_worst, input_worst2(1, :),'b*-')
hold on
plot(t_worst, y_worst2(3, :), 'r*-')
legend('input', 'output')
result
norm(y_worst2(3,end)) / norm(input_worst2, 'fro')

%% With constant disturbance
d_const = DisturbanceConstantWindow('const', {[1]}, [1:n-1], [n, 1]);
lft_reach = lft_reach.addDisturbance({d_const});
result2 = iqcAnalysis(lft_reach)

input_worst_const = [ones(1, n); zeros(3, n)];
y_worst_const = simulate(lft_original, input_worst_const);
figure
plot(t_worst, input_worst_const(1, :),'b*-')
hold on
plot(t_worst, y_worst_const(3, :), 'r*-')
legend('input', 'output')

norm(y_worst_const(3,end)) / norm(input_worst_const, 'fro')

%% With White noise
band = pi;
d_white = DisturbanceBandedWhite('white', {[1]}, band, [n, 1]);
lft_reach = lft_reach.removeDisturbance(2).addDisturbance({d_white});
options = AnalysisOptions('solver', 'mosek');
% result_white = iqcAnalysis(lft_reach, 'analysis_options', options)
discrete = true;

m(2) = MultiplierBandedWhite(d_white, size(lft_reach, 2), discrete, 'pole', linspace(-.9, .9, 5));
options = AnalysisOptions('solver', 'mosek');
result_white = iqcAnalysis(lft_reach, 'multipliers_disturbance', m, 'analysis_options', options)

input_white = [randn(1, n); zeros(3, n)];
y_white = simulate(lft_original, input_white);
figure
plot(t_worst, input_white(1, :),'b*-')
hold on
plot(t_worst, y_white(3, :), 'r*-')
legend('input', 'output')

norm(y_white(3,end)) / norm(input_white, 'fro')

%% symbolic to LFT
syms Cd Cl
a_sym = 1 + Cd*Cl;
b_sym = Cl;
c_sym = Cd + Cl;
d_sym = 3;

Cd = DeltaSlti('Cd');
Cl = DeltaSltv('Cl');

a = eval(a_sym)
b = eval(b_sym)
c = eval(c_sym)
d = toLft(d_sym)

timestep = -1;
lft = toLft(a, b, c, d, timestep)
