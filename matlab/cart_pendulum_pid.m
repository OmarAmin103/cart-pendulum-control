% PID Motion Control of the Cart-Pendulum System (original coursework script, June 2026)
% One script: (1) plots the closed-loop step response, (2) builds + runs the
% Simulink PID control model.  Run:  >> cart_pendulum_pid

clear; clc; close all; bdclose all;

% Plant + actuator parameters
M = 5; m = 1; k = 10; l = 0.5; mu = 0.7; g = 9.81;
Kt = 0.5;                 % rack & pinion motor constant
r  = 0.2;                 % commanded cart position (step reference) [m]

% Tuned PID gains
Kp = 180; Ki = 40; Kd = 120;

% (1) Closed-loop step response by ode45
z0 = [0;0;0;0;0];         % [x ; xd ; theta ; thetad ; integral of error]
opts = odeset('RelTol',1e-8,'AbsTol',1e-10);
[t,z] = ode45(@(t,z) loop(t,z,M,m,k,l,mu,g,Kt,r,Kp,Ki,Kd), [0 8], z0, opts);
x = z(:,1); th = z(:,3);

figure('Color','w','Position',[100 100 980 380]);
subplot(1,2,1); plot(t,x,'b','LineWidth',1.8); hold on
   yline(r,'k--','reference'); grid on
   title(sprintf('Tuned PID step response  (K_p=%g, K_i=%g, K_d=%g)',Kp,Ki,Kd));
   xlabel('t [s]'); ylabel('x [m]');
subplot(1,2,2); plot(t,rad2deg(th),'r','LineWidth',1.5); grid on
   title('Pendulum angle during the manoeuvre'); xlabel('t [s]'); ylabel('\theta [deg]');

% (2) Build and run the Simulink control model
try
    mdl = 'cartpend_pid';
    if bdIsLoaded(mdl), close_system(mdl,0); end
    build_pid_model(mdl,Kt,r,Kp,Ki,Kd);
    open_system(mdl);
    sim(mdl);
    open_system([mdl '/Scope']);
    fprintf('\nDone. Figure plotted, Simulink model "%s.slx" built and run.\n',mdl);
catch ME
    warning('Figure is ready. Simulink step reported: %s', ME.message);
end

% ---- closed-loop dynamics used by ode45 ----
function dz = loop(~,z,M,m,k,l,mu,g,Kt,r,Kp,Ki,Kd)
   x=z(1); xd=z(2); th=z(3); thd=z(4); ei=z(5);
   e = r - x;
   u = Kp*e + Ki*ei - Kd*xd;          % PID (derivative on measurement)
   F = Kt*u;
   c=cos(th); sn=sin(th);
   A=[M+m 0.5*m*l*c; 0.5*m*l*c (m*l^2)/3];
   b=[0.5*m*l*thd^2*sn - mu*xd - k*x + F; -0.5*m*g*l*sn];
   acc=A\b;
   dz=[xd; acc(1); thd; acc(2); e];
end

% ---- builds the Simulink PID control loop ----
function build_pid_model(mdl,Kt,r,Kp,Ki,Kd)
   new_system(mdl);
   add_block('simulink/Sources/Step',[mdl '/Ref'], ...
       'Time','0','Before','0','After',num2str(r),'Position',[30 95 60 125]);
   add_block('simulink/Math Operations/Sum',[mdl '/Err'], ...
       'Inputs','+-','Position',[110 95 140 125]);
   add_block('simulink/Continuous/PID Controller',[mdl '/PID'], ...
       'P',num2str(Kp),'I',num2str(Ki),'D',num2str(Kd),'N','100', ...
       'Position',[190 85 270 135]);
   add_block('simulink/Math Operations/Gain',[mdl '/Kt'], ...
       'Gain',num2str(Kt),'Position',[320 95 360 125]);
   add_block('simulink/Signal Routing/Mux',[mdl '/pin'], ...
       'Inputs','2','Position',[410 90 415 200]);   % [state(4) ; F]
   add_block('simulink/User-Defined Functions/MATLAB Function', ...
       [mdl '/Plant'],'Position',[450 95 560 175]);
   add_block('simulink/Continuous/Integrator',[mdl '/Plant_Int'], ...
       'InitialCondition','[0;0;0;0]','Position',[600 110 640 150]);
   add_block('simulink/Math Operations/Gain',[mdl '/pick_x'], ...
       'Gain','[1 0 0 0]','Multiplication','Matrix(K*u)','Position',[690 115 730 145]);
   add_block('simulink/Sinks/Scope',[mdl '/Scope'], ...
       'NumInputPorts','1','Position',[780 110 820 150]);

   root = sfroot;
   cp = root.find('-isa','Stateflow.EMChart','Path',[mdl '/Plant']);
   cp.Script = sprintf(['function ds = fcn(in)\n' ...
       '    M=5; m=1; k=10; l=0.5; mu=0.7; g=9.81;\n' ...
       '    x=in(1); xd=in(2); th=in(3); thd=in(4); F=in(5);\n' ...
       '    c=cos(th); sn=sin(th);\n' ...
       '    A=[M+m,0.5*m*l*c;0.5*m*l*c,(m*l^2)/3];\n' ...
       '    b=[0.5*m*l*thd^2*sn-mu*xd-k*x+F; -0.5*m*g*l*sn];\n' ...
       '    acc=A\\b;\n    ds=[xd;acc(1);thd;acc(2)];\nend\n']);

   add_line(mdl,'Ref/1','Err/1','autorouting','on');
   add_line(mdl,'Err/1','PID/1','autorouting','on');
   add_line(mdl,'PID/1','Kt/1','autorouting','on');
   add_line(mdl,'Kt/1','pin/2','autorouting','on');
   add_line(mdl,'Plant_Int/1','pin/1','autorouting','on');
   add_line(mdl,'pin/1','Plant/1','autorouting','on');
   add_line(mdl,'Plant/1','Plant_Int/1','autorouting','on');
   add_line(mdl,'Plant_Int/1','pick_x/1','autorouting','on');
   add_line(mdl,'pick_x/1','Scope/1','autorouting','on');
   add_line(mdl,'pick_x/1','Err/2','autorouting','on');

   set_param(mdl,'SolverType','Variable-step','Solver','ode45', ...
                 'StopTime','8','RelTol','1e-8','AbsTol','1e-10');
   save_system(mdl);
end
