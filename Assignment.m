% DIGITAL PID CONTROLLER ASSIGNMENT
% MATLAB-compatible script for GNU Octave.
%
% Main goal:
%   Reproduce the lecture's discrete-time PID example using the
%   incremental PID difference equation and the lecture's plant.
%
% Controllers compared:
%   P, PI, PD, and PID.
%
% Lecture parameters:
%   Kp = 1, Ki = 2, Kd = 0.02, Ts = 0.1 seconds
%
% Lecture plant:
%   y[k+1] = 0.8*y[k] + 0.2*u[k]
%
% Run in GNU Octave:
%   octave-clean Assignment.m
%
% The Control package is used only for the closed-loop pole check.
% The simulations and response plots are calculated directly from
% the discrete-time difference equations.

clear;
clc;
close all;

%% 1. Simulation settings

Ts = 0.1;             % Sampling period in seconds
simulationTime = 10;  % Total simulation duration in seconds
N = round(simulationTime / Ts);

time = (0:N) * Ts;
reference = 1;        % Unit-step reference

% Plant model from the lecture:
% y[k+1] = 0.8*y[k] + 0.2*u[k]
plantA = 0.8;
plantB = 0.2;

%% 2. Controller gains

% Each row contains [Kp, Ki, Kd].
% Unused terms are set to zero to obtain P, PI, and PD controllers.

controllerNames = {'P', 'PI', 'PD', 'PID'};

controllerGains = [
    1, 0,    0;       % P
    1, 2,    0;       % PI
    1, 0,    0.02;    % PD
    1, 2,    0.02     % PID
];

numberOfControllers = size(controllerGains, 1);

%% 3. Allocate simulation data

% Each controller has its own output, error, and control-signal history.

y = zeros(numberOfControllers, N + 1);
e = zeros(numberOfControllers, N);
u = zeros(numberOfControllers, N);

%% 4. Simulate each digital controller

for controller = 1:numberOfControllers

    % Read the gains for the current controller.
    Kp = controllerGains(controller, 1);
    Ki = controllerGains(controller, 2);
    Kd = controllerGains(controller, 3);

    % Incremental PID coefficients from the lecture:
    %
    % u[k] = u[k-1] + b0*e[k] + b1*e[k-1] + b2*e[k-2]
    %
    % b0 = Kp + Ki*Ts + Kd/Ts
    % b1 = -Kp - 2*Kd/Ts
    % b2 = Kd/Ts

    b0 = Kp + Ki*Ts + Kd/Ts;
    b1 = -Kp - 2*Kd/Ts;
    b2 = Kd/Ts;

    % Initial conditions from the lecture.
    previousControl = 0;  % u[-1]
    previousError = 0;    % e[-1]
    olderError = 0;       % e[-2]

    % Sample-by-sample simulation.
    for k = 1:N

        % Calculate the tracking error.
        e(controller, k) = reference - y(controller, k);

        % Calculate the controller output using the incremental equation.
        u(controller, k) = previousControl ...
                         + b0 * e(controller, k) ...
                         + b1 * previousError ...
                         + b2 * olderError;

        % Apply the control signal to the plant.
        y(controller, k + 1) = plantA * y(controller, k) ...
                             + plantB * u(controller, k);

        % Update stored values for the next sampling instant.
        previousControl = u(controller, k);
        olderError = previousError;
        previousError = e(controller, k);

    end
end

%% 5. Display the PID coefficients

fprintf('\n============================================\n');
fprintf('       DISCRETE PID CONTROLLER RESULTS\n');
fprintf('============================================\n');
fprintf('Sampling time Ts = %.2f seconds\n', Ts);
fprintf('Plant: y[k+1] = %.1f*y[k] + %.1f*u[k]\n', plantA, plantB);

fprintf('\nPID coefficients for Kp=1, Ki=2, Kd=0.02:\n');

Kp = 1;
Ki = 2;
Kd = 0.02;

b0 = Kp + Ki*Ts + Kd/Ts;
b1 = -Kp - 2*Kd/Ts;
b2 = Kd/Ts;

fprintf('b0 = %.4f\n', b0);
fprintf('b1 = %.4f\n', b1);
fprintf('b2 = %.4f\n', b2);

fprintf('\nPID difference equation:\n');
fprintf('u[k] = u[k-1] + %.4f*e[k] + %.4f*e[k-1] + %.4f*e[k-2]\n', ...
        b0, b1, b2);

%% 6. Verify the first five PID samples against the lecture

pidIndex = 4;

fprintf('\nFirst five PID samples (lecture verification):\n');
fprintf(' k       y[k]       e[k]       u[k]      y[k+1]\n');

for k = 1:5
    fprintf('%2d    %8.4f   %8.4f   %8.4f   %8.4f\n', ...
            k-1, y(pidIndex,k), e(pidIndex,k), ...
            u(pidIndex,k), y(pidIndex,k+1));
end

%% 7. Calculate response measurements

finalValue = zeros(numberOfControllers, 1);
steadyStateError = zeros(numberOfControllers, 1);
riseTime = NaN(numberOfControllers, 1);
settlingTime = NaN(numberOfControllers, 1);
overshootPercent = zeros(numberOfControllers, 1);

for controller = 1:numberOfControllers

    response = y(controller, :);
    finalValue(controller) = response(end);

    % Steady-state tracking error relative to the requested reference.
    steadyStateError(controller) = abs(reference - response(end));

    % Rise time: time between first 10% and 90% crossings
    % of the response's final value.
    level10 = 0.10 * finalValue(controller);
    level90 = 0.90 * finalValue(controller);

    index10 = find(response >= level10, 1, 'first');
    index90 = find(response >= level90, 1, 'first');

    if ~isempty(index10) && ~isempty(index90)
        riseTime(controller) = time(index90) - time(index10);
    end

    % Percent overshoot relative to the final value.
    if abs(finalValue(controller)) > eps
        overshootPercent(controller) = max(0, ...
            (max(response) - finalValue(controller)) ...
            / abs(finalValue(controller)) * 100);
    end

    % Settling time: first sample after which every remaining
    % sample stays inside the +/-2% band around the final value.
    tolerance = 0.02 * abs(finalValue(controller));

    for k = 1:length(response)
        remainingResponse = response(k:end);

        if all(abs(remainingResponse - finalValue(controller)) <= tolerance)
            settlingTime(controller) = time(k);
            break;
        end
    end
end

%% 8. Print the comparison table

fprintf('\nController comparison:\n');
fprintf('%-8s %-12s %-14s %-12s %-14s\n', ...
        'Type', 'Final value', 'Step error', 'Rise time', 'Settling time');

for controller = 1:numberOfControllers
    fprintf('%-8s %-12.4f %-14.4f %-12.4f %-14.4f\n', ...
        controllerNames{controller}, ...
        finalValue(controller), ...
        steadyStateError(controller), ...
        riseTime(controller), ...
        settlingTime(controller));
end

fprintf('\nOvershoot:\n');
for controller = 1:numberOfControllers
    fprintf('%s: %.2f%%\n', ...
        controllerNames{controller}, overshootPercent(controller));
end

%% 9. Plot the four closed-loop responses

figure(1);

plot(time, y(1,:), 'LineWidth', 1.5);
hold on;
plot(time, y(2,:), 'LineWidth', 1.5);
plot(time, y(3,:), 'LineWidth', 1.5);
plot(time, y(4,:), 'LineWidth', 1.5);

% The reference is shown as a dashed horizontal line.
plot(time, reference * ones(size(time)), '--', 'LineWidth', 1.2);

grid on;
xlabel('Time (seconds)');
ylabel('System output y[k]');
title('P, PI, PD, and PID Controller Responses');
legend('P', 'PI', 'PD', 'PID', 'Reference', 'Location', 'southeast');
hold off;

% Save a copy of the response graph in the project directory.
print('PID_Controller_Comparison.png', '-dpng', '-r150');

%% 10. Plot the PID control signal

figure(2);

stairs(time(1:N), u(pidIndex,:), 'LineWidth', 1.5);
grid on;
xlabel('Time (seconds)');
ylabel('Control signal u[k]');
title('PID Controller Control Signal');

print('PID_Control_Signal.png', '-dpng', '-r150');

%% 11. Check closed-loop poles using the Control package

% The transfer-function check is separate from the direct
% sample-by-sample simulation above.
%
% Discrete plant:
% G(z) = 0.2 / (z - 0.8)
%
% Controller:
% C(z) = Kp + Ki*Ts/(1-z^(-1)) + Kd/Ts*(1-z^(-1))
%
% A discrete-time closed-loop system is stable when all its poles
% have magnitude strictly less than 1.

fprintf('\nClosed-loop pole check:\n');

try
    % Octave requires its Control package to be loaded explicitly.
    % MATLAB users need the Control System Toolbox available.
    if exist('OCTAVE_VERSION', 'builtin')
        pkg load control;
    end

    z = tf('z', Ts);
    G = plantB / (z - plantA);

    for controller = 1:numberOfControllers

        Kp = controllerGains(controller, 1);
        Ki = controllerGains(controller, 2);
        Kd = controllerGains(controller, 3);

        C = Kp + Ki*Ts/(1-z^(-1)) + Kd/Ts*(1-z^(-1));
        closedLoop = feedback(C*G, 1);

        closedLoopPoles = pole(closedLoop);
        largestPoleMagnitude = max(abs(closedLoopPoles));

        isStable = largestPoleMagnitude < 1;

        fprintf('%s: max |pole| = %.4f, stable = %s\n', ...
                controllerNames{controller}, ...
                largestPoleMagnitude, ...
                mat2str(isStable));
    end

catch
    fprintf(['Pole analysis could not be completed. ', ...
             'Check that the Octave Control package is installed.\n']);
end

%% 12. Finish

fprintf('\nSimulation complete.\n');
fprintf('Generated files:\n');
fprintf('  PID_Controller_Comparison.png\n');
fprintf('  PID_Control_Signal.png\n');
fprintf('\n');
