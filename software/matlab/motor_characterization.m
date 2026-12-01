%% RPOD motor characterization -- unloaded bench, 30 Nov 2026
% Reproduces the MATLAB exercise from the actual archived measurements.
clear; clc; close all;
repo = fileparts(fileparts(fileparts(mfilename('fullpath'))));
D = readtable(fullfile(repo,'data','wheel-tests','wheel_bench_20261130_183810.csv'));
PWM = [25 35 50];
RPM_L = zeros(size(PWM)); RPM_R = RPM_L;
for j = 1:numel(PWM)
    d = D(strcmp(D.mode,'P') & D.target_L == PWM(j),:);
    RPM_L(j) = mean(d.rpm_L(end-9:end));
    RPM_R(j) = mean(d.rpm_R(end-9:end));
end
model_L = polyfit(PWM,RPM_L,1)
model_R = polyfit(PWM,RPM_R,1)
PWM_fit = 25:0.1:50;
figure; plot(PWM,RPM_L,'bo',PWM,RPM_R,'ro'); hold on;
plot(PWM_fit,polyval(model_L,PWM_fit),'b-',PWM_fit,polyval(model_R,PWM_fit),'r-');
xlabel('PWM'); ylabel('Wheel Speed (RPM)'); title('Romi Motor Characterization');
legend('Left Data','Right Data','Left Model','Right Model','Location','best'); grid on;
%% Dynamic response at PWM 35
D = D(D.test == 2,:);
t = D.elapsed_ms/1000; dt = D.dt_ms/1000; t_start=t-dt;
wL=D.rpm_L; wR=D.rpm_R;
ss_L=mean(wL(end-9:end)); ss_R=mean(wR(end-9:end));
figure; plot(t,wL,'bo-',t,wR,'ro-'); hold on;
yline(0.632*ss_L,'b--'); yline(0.632*ss_R,'r--');
xlabel('Time (s)'); ylabel('Wheel Speed (RPM)'); title('Motor Step Response at PWM 35');
legend('Left Motor','Right Motor'); grid on;
%% Fit first-order time constants using interval-average speeds
% omega(t)=ss*(1-exp(-t/tau)), averaged over each encoder interval.
tau_values=0.005:0.001:0.2;
MSE_L=zeros(size(tau_values)); MSE_R=MSE_L;
for k=1:numel(tau_values)
    tau=tau_values(k);
    factor=1-(tau./dt).*(exp(-t_start/tau)-exp(-t/tau));
    MSE_L(k)=mean((wL-ss_L*factor).^2);
    MSE_R(k)=mean((wR-ss_R*factor).^2);
end
[~,idx_L]=min(MSE_L); [~,idx_R]=min(MSE_R);
tau_L=tau_values(idx_L)
tau_R=tau_values(idx_R)
figure; plot(tau_values,MSE_L,'b-',tau_values,MSE_R,'r-'); hold on;
xline(tau_L,'b--'); xline(tau_R,'r--');
xlabel('Time Constant (s)'); ylabel('Mean Squared Error (RPM^2)');
title('Motor Parameter Estimation'); legend('Left Motor','Right Motor'); grid on;
