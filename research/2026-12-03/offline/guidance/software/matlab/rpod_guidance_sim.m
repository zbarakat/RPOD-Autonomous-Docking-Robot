%% RPOD v5 | offline curved approach and pulse tracking
% Ideal kinematics ONLY. No hardware interface or EKF integration.
% Frame: +x along approach, +y left, yaw CCW. Docked axle assumed at (0,0).
clear; clc; close all;
D=.070; B=.140; T=.300; settle=.350;
R=.0825; inner=.085725; goal=[-.16 0 0];
kmax=2/B*(35-10)/(35+10);
starts=[-.60 0 0; -.60 -.11 deg2rad(25); -.60 .20 deg2rad(-20); -.60 -.20 deg2rad(-20)];
figure('Name','RPOD v5 offline guidance'); tiledlayout(2,2);
for i=1:size(starts,1)
    p=planPath(starts(i,:),goal,kmax,R,inner);
    [h,status]=trackPath(starts(i,:),p,goal,D,B,T,settle,R,inner);
    fprintf('Case %d: %s | %d pulses | %.2f mm error | %.2f deg yaw | %.3f 1/m max curvature\n',i,status,size(h,1)-1,1000*h(end,7),rad2deg(h(end,4)),max(abs(p(:,5))));
    nexttile; hold on; axis equal; grid on;
    a=linspace(-pi/2,pi/2,200); plot(inner*cos(a),inner*sin(a),'k','LineWidth',2);
    plot(p(:,1),p(:,2),'--','LineWidth',1.5); plot(h(:,2),h(:,3),'LineWidth',1.5);
    plot(goal(1),goal(2),'kx','MarkerSize',9);
    a=linspace(0,2*pi,100); plot(h(end,2)+R*cos(a),h(end,3)+R*sin(a),':');
    xlabel('x (m)'); ylabel('y (m)'); title(sprintf('Case %d: %s',i,strrep(status,'_',' ')));
    legend('Ideal inner wall','Reference','Tracked','Pre-dock','Robot envelope','Location','best');
end
sgtitle('Ideal kinematic simulation — no physical docking claim');
figure('Name','Last case wheel commands'); stairs(h(:,1),h(:,5:6),'LineWidth',1.3); grid on;
xlabel('Pulse-cycle time (s)'); ylabel('Command RPM'); legend('Left','Right');
title('Pulse commands (each applied for 0.30 s; then 0.35 s settle)');

function p=planPath(start,goal,kmax,R,inner)
    u=linspace(0,1,1001)'; dist=norm(goal(1:2)-start(1:2)); best=inf; p=[];
    if dist<.02 || start(1)>=goal(1), error('Start must precede pre-dock.'); end
    for a=[.4 .6 .8 1 1.2 1.5]
        for b=[.4 .6 .8 1 1.2 1.5]
            p0=start(1:2); p3=goal(1:2);
            p1=p0+a*dist/3*[cos(start(3)) sin(start(3))]; p2=p3-b*dist/3*[1 0];
            xy=(1-u).^3.*p0+3*(1-u).^2.*u.*p1+3*(1-u).*u.^2.*p2+u.^3.*p3;
            v=3*((1-u).^2.*(p1-p0)+2*(1-u).*u.*(p2-p1)+u.^2.*(p3-p2));
            acc=6*((1-u).*(p2-2*p1+p0)+u.*(p3-2*p2+p1));
            speed=sqrt(sum(v.^2,2)); if min(speed)<1e-6, continue; end
            k=(v(:,1).*acc(:,2)-v(:,2).*acc(:,1))./speed.^3;
            if max(abs(k))>kmax || min(clearance(xy(:,1),xy(:,2),R,inner))<.005 || max(xy(:,1))>goal(1)+1e-9 || min(v(:,1))<=0, continue; end
            s=[0;cumsum(sqrt(sum(diff(xy).^2,2)))]; cost=s(end)+.005*trapz(s,k.^2);
            if cost<best, best=cost; p=[xy atan2(v(:,2),v(:,1)) s k]; end
        end
    end
    if isempty(p), error('No feasible sampled cubic path; reposition or expand planner.'); end
end

function [h,status]=trackPath(start,p,goal,D,B,T,settle,R,inner)
    [L,Rp]=meshgrid(10:35,10:35); pairs=[L(:) Rp(:)];
    % Match Python row-major enumeration for reproducible tie breaking.
    pairs=sortrows(pairs,[2 1]);
    v=mean(pairs,2)*pi*D/60; w=(pairs(:,2)-pairs(:,1))*pi*D/(60*B);
    state=start; h=[0 state 0 0 norm(state(1:2)-goal(1:2)) abs(wrapAngle(state(3)))]; idx=1; status='PULSE_LIMIT';
    for n=1:120
        if norm(state(1:2)-goal(1:2))<=.008 && abs(wrapAngle(state(3)))<=deg2rad(3), status='PRE_DOCK_REACHED'; break; end
        if state(1)>=goal(1)+.008, status='OVERSHOOT'; break; end
        [~,j]=min(sum((p(idx:end,1:2)-state(1:2)).^2,2)); idx=idx+j-1;
        target=p(idx,4)+min(.017,p(end,4)-p(idx,4)); refidx=find(p(:,4)>=target,1); if isempty(refidx), refidx=size(p,1); end
        ref=p(refidx,:); dtheta=w*T; ds=v*T;
        nxt=advance(state,ds,dtheta);
        cost=sum((nxt(:,1:2)-ref(1:2)).^2,2)+.025^2*wrapAngle(nxt(:,3)-ref(3)).^2;
        for f=linspace(0,1,11)
            sub=advance(state,ds*f,dtheta*f); cost(clearance(sub(:,1),sub(:,2),R,inner)<.005)=inf;
        end
        [c,j]=min(cost); if ~isfinite(c), status='CLEARANCE_STOP'; break; end
        state=nxt(j,:); h(end+1,:)=[n*(T+settle) state pairs(j,:) norm(state(1:2)-goal(1:2)) abs(wrapAngle(state(3)))]; %#ok<SAGROW>
    end
end

function p=advance(state,ds,a)
    half=a/2; factor=ones(size(a)); q=abs(half)>1e-10; factor(q)=sin(half(q))./half(q);
    p=[state(1)+ds.*factor.*cos(state(3)+half),state(2)+ds.*factor.*sin(state(3)+half),wrapAngle(state(3)+a)];
end
function c=clearance(x,y,R,inner)
    c=hypot(x,abs(y)-inner); q=x>=0; c(q)=abs(hypot(x(q),y(q))-inner); c=c-R;
end
function a=wrapAngle(a), a=mod(a+pi,2*pi)-pi; end
