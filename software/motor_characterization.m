clear;
clc;
close all;

% Experimental measurements
PWM = [25 35 50];

RPM_L = [27.124 38.583 55.250];
RPM_R = [20.334 31.792 47.167];

% Linear regression
model_L = polyfit(PWM, RPM_L, 1);
model_R = polyfit(PWM, RPM_R, 1);

disp(model_L);
disp(model_R);

% Generate points along the fitted lines
PWM_fit = 25:0.1:50;

RPM_fit_L = polyval(model_L, PWM_fit);
RPM_fit_R = polyval(model_R, PWM_fit);

% Plot measurements
figure;
plot(PWM, RPM_L, 'bo');
hold on;
plot(PWM, RPM_R, 'ro');

% Plot mathematical models
plot(PWM_fit, RPM_fit_L, 'b-');
plot(PWM_fit, RPM_fit_R, 'r-');

xlabel('PWM');
ylabel('Wheel Speed (RPM)');
title('Romi Motor Characterization');
legend('Left Data', 'Right Data', ...
    'Left Model', 'Right Model');
grid on;

%% Motor Transient Response

[file, folder] = uigetfile('*.csv');

data = readtable(fullfile(folder, file));

disp(data(1:5,:));

test2 = data(data.test == 2, :);

t = test2.elapsed_ms / 1000;

wL = test2.rpm_L;
wR = test2.rpm_R;

figure;

plot(t, wL, 'bo-');
hold on;
plot(t, wR, 'ro-');

xlabel('Time (s)');
ylabel('Wheel Speed (RPM)');
title('Motor Step Response at PWM 35');

legend('Left Motor', 'Right Motor');
grid on;

% Average the final 10 measurements
ss_L = mean(wL(end-9:end));
ss_R = mean(wR(end-9:end));

% Calculate 63.2% of steady-state speed
threshold_L = 0.632 * ss_L;
threshold_R = 0.632 * ss_R;

% Add horizontal reference lines
yline(threshold_L, 'b--');
yline(threshold_R, 'r--');

%% Estimate Motor Time Constants

tau_values = 0.005:0.001:0.2;

MSE_L = zeros(size(tau_values));
MSE_R = zeros(size(tau_values));

dt = test2.dt_ms / 1000;
t_start = t - dt;

for k = 1:length(tau_values)

    tau = tau_values(k);

    % Predict average speed within each sample interval
    factor = 1 - (tau ./ dt) .* ...
        (exp(-t_start/tau) - exp(-t/tau));

    pred_L = ss_L * factor;
    pred_R = ss_R * factor;

    % Calculate prediction errors
    MSE_L(k) = mean((wL - pred_L).^2);
    MSE_R(k) = mean((wR - pred_R).^2);

end

% Find the smallest errors
[~, idx_L] = min(MSE_L);
[~, idx_R] = min(MSE_R);

tau_L = tau_values(idx_L)
tau_R = tau_values(idx_R)

figure;

plot(tau_values, MSE_L, 'b-');
hold on;
plot(tau_values, MSE_R, 'r-');

xline(tau_L, 'b--');
xline(tau_R, 'r--');

xlabel('Time Constant (s)');
ylabel('Mean Squared Error');
title('Motor Parameter Estimation');

legend('Left Motor', 'Right Motor');
grid on;