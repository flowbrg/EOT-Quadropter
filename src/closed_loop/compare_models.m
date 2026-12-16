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

f_uav = @(x,u) dyn_uav(x, u, drone, batt, mot);

n_uav = 21;

% Hover motor references
u0 = wh * ones(4,1);

%% 2. Hover trimming

% Initial state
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

[A_uav, B_uav] = numerical_jacobian(f_uav, x_uav, u0);
C_uav = eye(n_uav);
D_uav = 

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
