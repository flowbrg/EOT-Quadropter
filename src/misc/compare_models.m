
%% compare_models.m
%
% Compare the frequency responses of:
%   - dyn     : mechanical model
%   - dyn_uav : mechanical + BLDC motors + battery
%
% Analysis:
%   1. Hover trimming
%   2. Numerical linearization
%   3. Virtual input transformation
%   4. Bode plots
%   5. Singular value plots

clear;
clc;
close all;

%% 1. Load parameters and define models
load('data/params.mat');

addpath('model');

wh = drone.w_h;

f_dyn = @(x,u) dyn(x, u, drone);
f_uav = @(x,u) dyn_uav(x, u, drone, batt, mot);

n_dyn = 12;
n_uav = 21;

% Hover motor references
u0 = wh * ones(4,1);

%% 2. Hover trimming

% Mechanical model initial state
x_dyn = zeros(n_dyn,1);
x_dyn(1:3) = xi0;

% Full model initial state
x_uav = [xi0;
         zeros(9,1);
         w0_motor;
         SoC0;
         zeros(4,1)];

% Initialize motor reference states
x_uav(13:16) = u0;

% Find integrator states such that motor accelerations vanish
z0 = zeros(4,1);

try
    options = optimoptions('fsolve', ...
        'Display', 'off', ...
        'FunctionTolerance', 1e-12, ...
        'StepTolerance', 1e-12);

    z0 = fsolve(@(z) trim_residual(z, x_uav, u0, f_uav), ...
                z0, options);

catch
    warning('fsolve failed. Using simulation-based trimming.');

    [~, X] = ode15s(@(t,x) f_uav(x,u0), [0 20], x_uav);

    z0 = X(end,18:21).';
end

x_uav(18:21) = z0;

% Check trim residual
dx = f_uav(x_uav,u0);

fprintf('Hover trim residual:\n');
fprintf('  Motor acceleration: %.3e rad/s^2\n', norm(dx(13:16)));
fprintf('  Integrator states : %.3e\n\n', norm(dx(18:21)));

%% 3. Numerical linearization

[A_dyn, B_dyn] = numerical_jacobian(f_dyn, x_dyn, u0);
[A_uav, B_uav] = numerical_jacobian(f_uav, x_uav, u0);

%% 4. Define virtual inputs and outputs

% Virtual inputs:
%   1. Collective
%   2. Roll
%   3. Pitch
%   4. Yaw

% Motor mixing matrix
M = [ 1  0 -1  1;
      1 -1  0 -1;
      1  0  1  1;
      1  1  0 -1];

input_names  = {'collective','roll','pitch','yaw'};
output_names = {'z','\phi','\theta','\psi'};

% Output state indices: z, phi, theta, psi
output_idx = [3 7 8 9];

% Output matrices
C_dyn = zeros(4,n_dyn);
C_uav = zeros(4,n_uav);

C_dyn(sub2ind(size(C_dyn),1:4,output_idx)) = 1;
C_uav(sub2ind(size(C_uav),1:4,output_idx)) = 1;

% State-space models
G_dyn = ss(A_dyn, B_dyn*M, C_dyn, zeros(4));

G_uav = ss(A_uav, B_uav*M, C_uav, zeros(4));

G_dyn.InputName = input_names;
G_uav.InputName = input_names;

%% 5. Frequency range

w = logspace(-1, 3, 800);

%% 6. Bode plots

figure('Name','Bode plots','Color','w');

for i = 1:4

    % Frequency responses of diagonal channels
    H_dyn = squeeze(freqresp(G_dyn(i,i), w));
    H_uav = squeeze(freqresp(G_uav(i,i), w));

    % Magnitude
    subplot(2,4,i);

    semilogx(w, 20*log10(abs(H_dyn)), ...
        'b', 'LineWidth', 1.4);
    hold on;

    semilogx(w, 20*log10(abs(H_uav)), ...
        'r--', 'LineWidth', 1.4);

    grid on;
    title([input_names{i} ' \rightarrow ' output_names{i}]);
    ylabel('Magnitude [dB]');

    % Phase
    subplot(2,4,4+i);

    semilogx(w, rad2deg(unwrap(angle(H_dyn))), ...
        'b', 'LineWidth', 1.4);
    hold on;

    semilogx(w, rad2deg(unwrap(angle(H_uav))), ...
        'r--', 'LineWidth', 1.4);

    grid on;
    xlabel('\omega [rad/s]');
    ylabel('Phase [deg]');

end

% Common legend
legend('dyn','dyn\_uav','Location','best');

sgtitle('Bode comparison: mechanical vs full model');

%% 7. Singular value analysis

% Singular values of both MIMO systems
sigma_dyn = sigma(G_dyn,w);
sigma_uav = sigma(G_uav,w);

% Convert to dB
sigma_dyn_dB = 20*log10(sigma_dyn);
sigma_uav_dB = 20*log10(sigma_uav);

% Singular value ratio in dB
sigma_ratio_dB = 20*log10(sigma_uav ./ sigma_dyn);

figure('Name','Singular values','Color','w');

% Absolute singular values
subplot(1,2,1);

semilogx(w, sigma_dyn_dB.', ...
    'b', 'LineWidth', 1.4);
hold on;

semilogx(w, sigma_uav_dB.', ...
    'r--', 'LineWidth', 1.4);

grid on;
xlabel('\omega [rad/s]');
ylabel('Singular values [dB]');

title('MIMO singular values');
legend('dyn','dyn\_uav','Location','best');

% Relative difference
subplot(1,2,2);

semilogx(w, sigma_ratio_dB.', ...
    'LineWidth', 1.4);

hold on;
yline(0,'k:');

grid on;
xlabel('\omega [rad/s]');
ylabel('Singular value ratio [dB]');

title('Effect of motors and battery');

sgtitle('Singular value comparison');

%% Local functions

function residual = trim_residual(z, x, u, f)

    x(18:21) = z;

    dx = f(x,u);

    residual = dx(13:16);

end


function [A,B] = numerical_jacobian(f, x0, u0)

    nx = numel(x0);
    nu = numel(u0);

    A = zeros(nx,nx);
    B = zeros(nx,nu);

    % State Jacobian
    for i = 1:nx

        h = 1e-6 * max(1,abs(x0(i)));

        xp = x0;
        xm = x0;

        xp(i) = xp(i) + h;
        xm(i) = xm(i) - h;

        A(:,i) = (f(xp,u0) - f(xm,u0)) / (2*h);

    end

    % Input Jacobian
    for i = 1:nu

        h = 1e-6 * max(1,abs(u0(i)));

        up = u0;
        um = u0;

        up(i) = up(i) + h;
        um(i) = um(i) - h;

        B(:,i) = (f(x0,up) - f(x0,um)) / (2*h);

    end

end
