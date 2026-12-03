%% RPOD v5: view Python-generated simulation data in MATLAB
% This script plots saved data; it does not rerun the EKF.
clear; clc; close all;
root=fileparts(mfilename('fullpath')); data=fullfile(root,'results');
figure('Name','RPOD v5 fusion paths'); tiledlayout(2,2);
for i=1:4
    p=readtable(fullfile(data,sprintf('case%d_ref.csv',i)));
    d=readtable(fullfile(data,sprintf('case%d_DR.csv',i)));
    e=readtable(fullfile(data,sprintf('case%d_EKF.csv',i)));
    nexttile; hold on; grid on; axis equal;
    plot(p.x,p.y,'--','LineWidth',1.3); plot(d.true_x,d.true_y,'LineWidth',1.5);
    plot(e.true_x,e.true_y,'LineWidth',1.5); plot(e.est_x,e.est_y,':','LineWidth',1.5);
    xline(-.30,':','Camera cutoff'); plot(-.16,0,'x','MarkerSize',9);
    xlabel('x (m)'); ylabel('y (m)'); title(sprintf('Case %d',i));
    legend('Reference','Dead reckoning truth','EKF truth','EKF estimate','Location','best');
end
sgtitle('Simulated pre-dock approaches, not hardware results');
figure('Name','Case 4 position estimation error'); hold on; grid on;
plot(d.time_s,1000*hypot(d.true_x-d.est_x,d.true_y-d.est_y),'LineWidth',1.5);
plot(e.time_s,1000*hypot(e.true_x-e.est_x,e.true_y-e.est_y),'LineWidth',1.5);
s=readtable(fullfile(data,'summary.csv')); q=s.case==4 & s.seed==104 & strcmp(s.mode,'EKF');
xline(s.dropout_s(q),'--','EKF camera loss'); xlabel('Time (s)'); ylabel('Position error (mm)'); legend('Dead reckoning','EKF');
for name={'DR','EKF'}
    q=s.seed>=200 & strcmp(s.mode,name{1});
    fprintf('%s: %d/%d true pre-dock successes, mean RMSE %.2f mm, mean final error %.2f mm\n',name{1},sum(s.true_success(q)),sum(q),mean(s.position_rmse_mm(q),'omitnan'),mean(s.final_mm(q),'omitnan'));
end
