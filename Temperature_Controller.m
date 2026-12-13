% Temperature_Controller.m
% Simple PID-based room temperature controller simulation for GNU Octave.
% Raises room temperature from 20 C to a target of 60 C over 300 seconds.

clear; clc; close all;

% -------------------------------------------------------------------------
% 1. Simulation and Thermal Model Parameters
% -------------------------------------------------------------------------
Tambient   = 20;    % Outdoor / surrounding ambient temperature (deg C)
T_init     = 20;    % Initial room temperature at t = 0 (deg C)
T_target   = 60;    % Desired target temperature / setpoint (deg C)
Ts         = 1;     % Sampling time step (seconds)
t_total    = 300;   % Total simulation duration (seconds)
tau        = 60;    % Thermal time constant of the room (seconds)
heaterRise = 70;    % Steady-state temp rise at 100% heater power (deg C)

% -------------------------------------------------------------------------
% 2. PID Controller Gains and Limits
% -------------------------------------------------------------------------
Kp = 3;             % Proportional gain
Ki = 0.08;          % Integral gain
Kd = 10;            % Derivative gain

power_min = 0;      % Minimum heater power (%)
power_max = 100;    % Maximum heater power (%)

% Optional anti-windup clamp on the integral contribution (deg C or power units)
integral_max = 100;
integral_min = -100;

% -------------------------------------------------------------------------
% 3. Initialize Arrays and State Variables
% -------------------------------------------------------------------------
n_steps = floor(t_total / Ts) + 1;
time    = (0 : n_steps - 1) * Ts;

T       = zeros(1, n_steps);   % Measured / simulated room temperature (deg C)
error_t = zeros(1, n_steps);   % Temperature error: target - current (deg C)
power   = zeros(1, n_steps);   % Heater power command (0 to 100 %)

P_term  = zeros(1, n_steps);   % Proportional term history
I_term  = zeros(1, n_steps);   % Integral term history
D_term  = zeros(1, n_steps);   % Derivative term history

T(1) = T_init;
integral_acc = 0;              % Accumulated integral term

% -------------------------------------------------------------------------
% 4. Main Simulation Loop
% -------------------------------------------------------------------------
for k = 1 : (n_steps - 1)
    % Step 1: Calculate temperature error
    err = T_target - T(k);
    error_t(k) = err;

    % Step 2: Calculate P, I, and D terms
    % Proportional term responds to current error
    p_val = Kp * err;

    % Derivative on measurement (avoids derivative kick if setpoint changes)
    if k == 1
        dT_dt = 0;
    else
        dT_dt = (T(k) - T(k - 1)) / Ts;
    end
    d_val = -Kd * dT_dt;

    % Candidate integral update
    candidate_i = integral_acc + Ki * err * Ts;
    candidate_i = max(integral_min, min(integral_max, candidate_i));

    % Unsaturated power calculation
    raw_power = p_val + candidate_i + d_val;

    % Step 3 & 4: Clamp heater power to [0%, 100%] with anti-windup
    clamped_power = max(power_min, min(power_max, raw_power));

    % Update integral state only if not driving further into saturation
    is_saturated_high = (raw_power > power_max) && (err > 0);
    is_saturated_low  = (raw_power < power_min) && (err < 0);

    if ~(is_saturated_high || is_saturated_low)
        integral_acc = candidate_i;
    end

    % Recalculate final power using accepted integral state
    final_power = max(power_min, min(power_max, p_val + integral_acc + d_val));
    power(k) = final_power;

    % Store individual terms for inspection if needed
    P_term(k) = p_val;
    I_term(k) = integral_acc;
    D_term(k) = d_val;

    % Step 5: Update room temperature using discrete-time thermal model
    T(k + 1) = T(k) + (Ts / tau) * (Tambient - T(k) + heaterRise * (power(k) / 100));
end

% Record final error at the last sample
error_t(n_steps) = T_target - T(n_steps);
power(n_steps)   = power(n_steps - 1);

% -------------------------------------------------------------------------
% 5. Calculate and Print Summary Results
% -------------------------------------------------------------------------
final_temp  = T(n_steps);
final_error = error_t(n_steps);
max_temp    = max(T);

% Overshoot above target temperature (if max_temp exceeds T_target)
overshoot_deg = max(0, max_temp - T_target);
overshoot_pct = (overshoot_deg / (T_target - T_init)) * 100;

% First time the room temperature reaches or exceeds the target temperature
reached_idx = find(T >= T_target, 1, 'first');
if isempty(reached_idx)
    time_to_target = NaN;
else
    time_to_target = time(reached_idx);
end

fprintf('=== PID Temperature Controller Simulation Summary ===\n');
fprintf('Final room temperature : %.2f C\n', final_temp);
fprintf('Final temperature error: %.2f C\n', final_error);
fprintf('Maximum temperature    : %.2f C\n', max_temp);
if overshoot_deg > 0
    fprintf('Overshoot              : %.2f C (%.2f%% of setpoint step)\n', overshoot_deg, overshoot_pct);
else
    fprintf('Overshoot              : None (0.00 C)\n');
end
if isnan(time_to_target)
    fprintf('Time to reach target   : Target (%.1f C) not reached within %.0f s\n', T_target, t_total);
else
    fprintf('Time to reach target   : %.0f s\n', time_to_target);
end

% -------------------------------------------------------------------------
% 6. Generate and Save Graphs as PNG Files
% -------------------------------------------------------------------------
% Graph 1: Temperature Response
fig1 = figure(1);
clf;
plot(time, T, 'b-', 'LineWidth', 2);
hold on;
plot(time, T_target * ones(size(time)), 'r--', 'LineWidth', 1.5);
hold off;
grid on;
xlabel('Time (seconds)');
ylabel('Temperature (deg C)');
title('Room Temperature Response vs. Target Setpoint');
legend('Room Temperature', 'Target Temperature (60 C)', 'Location', 'southeast');
ylim([min([T, T_target]) - 2, max([T, T_target]) + 5]);
saveas(fig1, 'temperature_response.png');

% Graph 2: Heater Power
fig2 = figure(2);
clf;
plot(time, power, 'k-', 'LineWidth', 2);
grid on;
xlabel('Time (seconds)');
ylabel('Heater Power (%)');
title('Electric Heater Power Over Time');
ylim([-5, 105]);
saveas(fig2, 'heater_power.png');

fprintf('Saved graphs: temperature_response.png and heater_power.png\n');