clear all 
a = 400+6371;
mu = 3.986004418 * 10^5; %km3s.
n =  sqrt(mu/a^3);
m = 4.3;
%Learning rates
%Proportional
% gam_Pe=10e3;
% gam_Px=10e2;
% gam_Pu=25*10e3;
% 
% gam_P = diag([gam_Pe,gam_Px,gam_Pu]);
% %Integral
% gam_Ie=100;
% gam_Ix=10;
% gam_Iu=10;
% gam_I = diag([gam_Ie,gam_Ix,gam_u]);


wn = 0.13;
zeta=0.9;
[a,b,c,d]=tf2ss([wn^2],[1,2*zeta*wn,wn^2])

A = [0 0 0 1 0 0;
     0 0 0 0 1 0;
     0 0 0 0 0 1;
     3*n^2 0 0 0 2*n 0;
     0 0 0 -2*n 0 0;
     0 0 -n^2 0 0 0];

B = [0 0 0;
     0 0 0;
     0 0 0;
     1 0 0;
     0 1 0;
     0 0 1];

C = [eye(3),zeros(3)];

D = zeros(3,3);
sys=ss(A,B,C,D);

state0=[1;1;1;0;0;0];

%Parallel Feedback
Kp=200;
w=2.5;

open('Adaptive_Control_Project.slx')

%%
time_span1=out.out.Time;
ym1=out.out.Data(:,1);
yp1=out.out.Data(:,2);

time_span_ref=out.out2.Time;
ref=out.out2.Data();

ym_pos_del=out.out1.Data(:,1);
yp_pos_del=out.out1.Data(:,2);

ym_neg_del=out.out3.Data(:,1);
yp_neg_del=out.out3.Data(:,2);

y_pd_nom = out.PD_nom.Data();
y_pd_neg = out.PD_neg.Data();
y_pd_pos = out.PD_pos.Data();

ym_dist=out.out_dist.Data(:,1);
yp_dist=out.out_dist.Data(:,2);
y_pd_dist = out.PD_dist.Data();

% figure(1)
% hold on
% plot(time_span_ref,ref)
% hold off
% title('Reference Input')
% xlabel('Time(s)')
% ylabel('Output of Axis(m)')

% figure(1)
% hold on
% plot(time_span_ref,ref)
% plot(time_span1,ym1)
% plot(time_span1,yp1,'--')
% plot(time_span1,y_pd_nom)
% hold off
% title('Base line Simulation with Parameters from Barkana')
% xlabel('Time(s)')
% ylabel('Output of Axis (m)')
% legend('Reference','Ideal Model Output','Plant Output','PD Control')
% figure(2)
% hold on
% plot(time_span1,abs(ym1-yp1))
% hold off
% title('Error between model and plant')
% xlabel('Time(s)')
% ylabel('Error(m)')
% 
% figure(3)
% hold on
% plot(time_span1,ym_pos_del)
% plot(time_span1,yp_pos_del,'--')
% plot(time_span1,y_pd_pos)
% hold off
% title('Mass = 2*Nominal Mass')
% xlabel('Time(s)')
% ylabel('Output of Axis (m)')
% legend('Ideal Model Output','Plant Output','PD Control')
% figure(4)
% hold on
% plot(time_span1,abs(ym_pos_del-yp_pos_del))
% hold off
% title('Error between model and plant for +delta mass case')
% xlabel('Time(s)')
% ylabel('Error(m)')
% 
% figure(5)
% hold on
% plot(time_span1,ym_neg_del)
% plot(time_span1,yp_neg_del,'--')
% plot(time_span1,y_pd_neg)
% hold off
% title('Mass = 0.2*Nominal Mass')
% xlabel('Time(s)')
% ylabel('Output of Axis (m)')
% legend('Ideal Model Output','Plant Output','PD Control')
% figure(6)
% hold on
% plot(time_span1,abs(ym_neg_del-yp_neg_del))
% hold off
% title('Error between model and plant for -delta mass case')
% xlabel('Time(s)')
% ylabel('Error(m)')


figure(7)
hold on
plot(time_span1,ym_dist)
plot(time_span1,yp_dist,'--')
plot(time_span1,y_pd_dist)
hold off
title('u_{perb}=0.1sin(0. 1t)')
xlabel('Time(s)')
ylabel('Output of Axis (m)')
legend('Ideal Model Output','Plant Output','PD Control')

figure(6)
hold on
plot(time_span1,abs(ym_dist-yp_dist))
hold off
title('Error between model and plant for disturbance')
xlabel('Time(s)')
ylabel('Error(m)')