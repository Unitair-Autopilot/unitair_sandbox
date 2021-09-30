% Reads the results CSV outputted by `gentraj`, constructs a Ulft that encodes
% the UAV dynamics linearized about the optimized trajectory, and builds
% symbolic objects for said linear dynamics.

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%
disp('Loading trajectory...');

traj = readmatrix('bld/traj.csv');
traj = traj(1:end-1,:);
[n, ~] = size(traj);
% n = 25;
times = traj(:,1);
timestep = mean(diff(times));

references = traj(:,2:4);
states = traj(:,5:14);
controls = traj(:,15:18);

a = cell(1,n);
b = cell(1,n);
c = cell(1,n);
d = cell(1,n);
k = cell(1,n);
for t = 1 : n
    a{t} = reshape(traj(t,19:99), 9, 9)';
    b{t} = reshape(traj(t,100:135), 4, 9)';
    c{t} = eye(9);
    d{t} = zeros(9,4);
    k{t} = reshape(traj(t,136:end), 9, 4)';
end
original_hp = [n - 1, 1];
lft = Ulft(a, b, c, d, DeltaDelayZ(9, timestep), 'horizon_period', original_hp);
lft_reach = generateReachabilityLft(lft, n-1);

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%
p  = sym( 'p', [3,1], 'real');
v  = sym( 'v', [3,1], 'real');
q  = sym( 'q', [1,4], 'real'); R = simplify(SO3tools.orthm(q));
u  = sym( 'u',        'real');
w  = sym( 'w', [3,1], 'real'); W = SO3tools.skewm(w);
g  = sym( 'g', [3,1], 'real');
m  = sym( 'm',        'positive');
cd = sym('cd',        'positive');
cl = sym('cl',        'positive');
dt = sym('dt',        'positive');
I  = eye(3);
O  = zeros(3);
o  = zeros(3,1);

sub_p  = true;
sub_v  = true;
sub_q  = true;
sub_u  = true;
sub_w  = true;
sub_g  = true;
sub_m  = true;
sub_cd = false;
sub_cl = false;
sub_dt = true;

for t = 1 : n

    if sub_p
        p = states(t,1:3)';
    end
    if sub_v
        v = states(t,4:6)';
    end
    if sub_q
        q = states(t,7:10);
        R = SO3tools.orthm(q);
    end
    if sub_u
        u = controls(t,1);
    end
    if sub_w
        w = controls(t,2:4)';
        if norm(w) < eps
            w = [eps; eps; eps];
        end
        W = SO3tools.skewm(w);
    end
    if sub_g
        g = [0; 0; -9.80665];
    end
    if sub_m
        m = 1.45;
    end
    if sub_cd
        cd = 0.001;
    end
    if sub_cl
        cl = 0;
%         cl = 140;
    end
    if sub_dt
        dt = timestep;
    end

    a_sym{t} = simplify(sym(...
        [I,                           R*dt,             -R*SO3tools.skewm(v*dt);...
         O, I - (diag([cd,0,cl])/m + W)*dt,             SO3tools.skewm(R'*g*dt);...
         O,                              O, SO3tools.orthm(SO3tools.exp(w*dt))']...
    ));
    b_sym{t} = simplify(sym(...
        [         o,                    O;...
         [dt/m;0;0], SO3tools.skewm(v*dt);...
                  o,                 dt*I]...
    ));
    c_sym{t} = sym(eye(9));
    d_sym{t} = sym(zeros(9,4));

    fprintf('%i/%i\n', t, n);
end

clear p v q R u w W g m cd cl dt I O o
clear sub_p sub_v sub_q sub_u sub_w sub_g sub_m sub_cd sub_cl sub_dt

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%% Build the uncertain, time-varying LFT
disp('Making Uncertain LFT')
n = 199;
% n = 25; % Reduced for faster turn around with smaller window
original_hp = [n - 1, 1];
cl = toLft(DeltaSltv('Cl', 1, -.05, .05));
cd = toLft(DeltaSltv('Cd', 1, -.05, .05));
a_lft = cell(1, n);
b_lft = cell(1, n);
c_lft = cell(1, n);
d_lft = cell(1, n);
for i = 1:n
    fprintf('%i/%i\n', i, n);
    a_lft{i} = eval(a_sym{i});
    b_lft{i} = eval(b_sym{i});
    c_lft{i} = eval(c_sym{i});
    d_lft{i} = eval(d_sym{i});
end
a_lft_a = cellfun(@(lft) lft.a{1}, a_lft, 'UniformOutput', false);
a_lft_b = cellfun(@(lft) lft.b{1}, a_lft, 'UniformOutput', false);
a_lft_c = cellfun(@(lft) lft.c{1}, a_lft, 'UniformOutput', false);
a_lft_d = cellfun(@(lft) lft.d{1}, a_lft, 'UniformOutput', false);
delta = a_lft{1}.delta.matchHorizonPeriod(original_hp);
a_lft = Ulft(a_lft_a, a_lft_b, a_lft_c, a_lft_d, delta,...
             'horizon_period', original_hp);
% a_lft = toLft(a_lft, original_hp);
b_lft = toLft(b_lft, original_hp);
c_lft = toLft(c_lft, original_hp);
d_lft = toLft(d_lft, original_hp);
% Make Uncertain LFT
lft_del = toLft(a_lft, b_lft, c_lft, d_lft, timestep);

%% Check that system representation is correct, analyze nominal system
% Sample for nominal system
cl_nom = toLft(0).matchHorizonPeriod(lft_del.horizon_period);
cd_nom = toLft(0.001).matchHorizonPeriod(lft_del.horizon_period); 
lft_del_nom = lft_del.sampleDeltas({'Cl', 'Cd'}, {cl_nom, cd_nom});
lft_del_nom = generateReachabilityLft(lft_del_nom, n - 1);
% Check how different sym-obtained nominal LFT is from num-obtained nominal lft
max_a = max(cellfun(@(m_sym, m_num) max(max(abs(m_sym - m_num))), lft_del_nom.a(1:n+1), lft_reach.a(1:n+1)))
max_b = max(cellfun(@(m_sym, m_num) max(max(abs(m_sym - m_num))), lft_del_nom.b(1:n+1), lft_reach.b(1:n+1)))
max_c = max(cellfun(@(m_sym, m_num) max(max(abs(m_sym - m_num))), lft_del_nom.c(1:n+1), lft_reach.c(1:n+1)))
max_d = max(cellfun(@(m_sym, m_num) max(max(abs(m_sym - m_num))), lft_del_nom.d(1:n+1), lft_reach.d(1:n+1)))
options = AnalysisOptions('solver', 'mosek', 'lmi_shift', 1e-5, 'verbose', true);
% iqcAnalysis(lft_del_nom - lft_reach, 'analysis_options', options)
iqcAnalysis(lft_del_nom, 'analysis_options', options) % Analysis on nominal system

%% Manipulate uncertainties in LFT
cd_lb = -1;
cd_ub = 1;
cl_lb = -1;
cl_ub = 1;
lft_del.delta.deltas{strcmp('Cd', lft_del.delta.names)}.lower_bound = cd_lb;
lft_del.delta.deltas{strcmp('Cd', lft_del.delta.names)}.upper_bound = cd_ub;
lft_del.delta.deltas{strcmp('Cd', lft_del.delta.names)} = lft_del.delta.deltas{2}.matchHorizonPeriod();
lft_del.delta.deltas{strcmp('Cl', lft_del.delta.names)}.lower_bound = cl_lb;
lft_del.delta.deltas{strcmp('Cl', lft_del.delta.names)}.upper_bound = cl_ub;
lft_del.delta.deltas{strcmp('Cl', lft_del.delta.names)} = lft_del.delta.deltas{3}.matchHorizonPeriod();
% lft_del = lft_del.removeUncertainty({'Cd'});
% lft_del = lft_del.removeUncertainty({'Cl'});

%% Make uncertain LFT a reachability problem with disturbances, analyze
lft_del_reach = generateReachabilityLft(lft_del, n - 1);
lft_del_reach = lft_del_reach.addDisturbance({DisturbanceTimeWindow('window', {[1,2,4]'}, n, lft_del_reach.horizon_period)});
lft_del_reach = lft_del_reach.addDisturbance({DisturbanceConstantWindow('const', {3}, [1:n-1], lft_del_reach.horizon_period)});
lft_del_reachn = lft_del_reach.normalizeLft;
% lft_del_reachn = 1e-6 .* lft_del_reachn;
% m(2) = MultiplierSlti(lft_del_reachn.delta.deltas{2}, 'basis_length', 3, 'basis_poles', linspace(-.8, .8, 2));
m(3) = MultiplierDeltaDefault();
lft_del
[result, valid, yal, lft_out] = iqcAnalysis(lft_del_reachn,...
                                          'analysis_options', options,...
                                          'multipliers_delta', m);
lft_out
result

%% Simulate uncertain system
Cl_samp = toLft(repmat({cl_ub}, 1, sum(lft_del.horizon_period)), lft_del.horizon_period);
Cln_samp = toLft(repmat({1}, 1, sum(lft_out.horizon_period)), lft_out.horizon_period);
Cd_samp = toLft(repmat({cd_ub}, 1, sum(lft_del.horizon_period)), lft_del.horizon_period);
Cdn_samp = toLft(repmat({1}, 1, sum(lft_out.horizon_period)), lft_out.horizon_period);
lft_del_samp = lft_del.sampleDeltas({'Cl', 'Cd'}, {Cl_samp, Cd_samp});
lft_out_samp = lft_out.sampleDeltas({'Cl', 'Cd'}, {Cln_samp, Cdn_samp});

u_signal = [zeros(2, n); ones(1, n); zeros(1, n)];
y_signal = simulate(lft_del_samp, u_signal);
y_reach = simulate(lft_out_samp, u_signal);
% Difference between final signals from original and reachability LFT
max(max(abs(y_reach(:, end) - y_signal(:, end))))

figure
plot(y_signal(:,:)', '*')
legend('p', 'q', 'r', 'u', 'v', 'w', 'r1', 'r2', 'r3')

simulation_norm = norm(y_signal(:, end)) / norm(u_signal, 'fro')

%% Check that analyzed LFT matches with given LFT
max_a = max(cellfun(@(m_sym, m_num) max(max(abs(m_sym - m_num))), lft_del_samp.a(1:199), lft_out_samp.a(1:199)));
max_b = max(cellfun(@(m_sym, m_num) max(max(abs(m_sym - m_num))), lft_del_samp.b(1:199), lft_out_samp.b(1:199)));

% cl_samp = toLft(cl_lb).matchHorizonPeriod(lft_del.horizon_period);
% cd_samp = toLft(cd_lb).matchHorizonPeriod(lft_del.horizon_period);
% samp_lft_del = lft_del.sampleDeltas({'Cl', 'Cd'}, {cl_samp, cd_samp});
% cl_norm = toLft(-1).matchHorizonPeriod(lft_del.horizon_period);
% cd_norm = toLft(-1).matchHorizonPeriod(lft_del.horizon_period);
% samp_lft_del_norm = lft_del_norm.sampleDeltas({'Cl', 'Cd'}, {cl_norm, cd_norm});
% max_a = max(cellfun(@(m_sym, m_num) max(max(abs(m_sym - m_num))), samp_lft_del_norm.a, samp_lft_del.a));
% max_b = max(cellfun(@(m_sym, m_num) max(max(abs(m_sym - m_num))), samp_lft_del_norm.b, samp_lft_del.b));
% max_c = max(cellfun(@(m_sym, m_num) max(max(abs(m_sym - m_num))), samp_lft_del_norm.c, samp_lft_del.c));
% max_d = max(cellfun(@(m_sym, m_num) max(max(abs(m_sym - m_num))), samp_lft_del_norm.d, samp_lft_del.d));
% iqcAnalysis(lft_del_nom - lft_del_nom_wrong, 'analysis_options', options)
% lft.c{n} = blkdiag(eye(3), zeros(6));
% lft = lft.addDisturbance({DisturbanceTimeWindow('dist', {[1;2;3;4]}, n, [n,1])});
% disp(lft);
% options = AnalysisOptions('init_cond_states', logical([0, 0, 0, 0, 0, 0, 1, 1, 1]),...
%                           'init_cond_ellipse', eye(3)/10);
% iqcAnalysis(lft, 'analysis_options', options)
% ||y(t)||^2 <= performance^2 * ||d||^2 + state_amplification^2
