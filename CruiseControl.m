%% ELEX7610 Final Project
% Automotive Cruise Control System
% Matthew Angeles

clear;
close all;
clc;

%% Vehicle Parameters

m = 1617;           % Vehicle mass including driver (kg)
b = 17.14;          % Resistance coefficient (Ns/m)
g = 9.81;           % Gravitational acceleration (m/s^2)
Fdmax = 9229;       % Estimated maximum driving force (N)

v0 = 100/3.6;       % Initial velocity (m/s)
vref = 120/3.6;     % Reference velocity (m/s)

Fd0 = b*v0;         % Initial driving force (N)
Fdref = b*vref;     % Required final driving force (N)
DeltaFd = Fdref-Fd0; % Change in driving force (N)

K = 1/b;            % DC gain
tau = m/b;          % Time constant (s)


%% Open-Loop System

sysOL = tf(1,[m b])

% Simulation time
t = 0:0.1:500;

% Calculate velocity deviation
DeltaV = step(DeltaFd*sysOL,t);

% Calculate actual vehicle velocity
v = v0 + DeltaV;

% Convert velocity to km/h
vkmh = v*3.6;

% Plot open-loop response
figure(1);
plot(t,vkmh,'b','LineWidth',1.5);
hold on;
plot(t,vref*3.6*ones(size(t)),'r--');
xlabel('Time (s)');
ylabel('Velocity (km/h)');
title('Open-Loop Vehicle Step Response');
legend('Actual Velocity','Reference Velocity');
grid on;

% Open-loop response characteristics
InfoOL = stepinfo(DeltaFd*sysOL)

% Open-loop steady-state velocity
vssOL = v0 + DeltaFd/b;

% Steady-state error (km/h)
essOL = (vref-vssOL)*3.6

% Open-loop characteristic root
PoleOL = roots([m b])


%% Effect of Vehicle Mass

% Vehicle masses to investigate (kg)
Mass = [1617 1687 1815];

figure(2);
hold on;

for i = 1:length(Mass)

    % Transfer function for each mass
    sysMass = tf(1,[Mass(i) b]);

    % Calculate velocity deviation
    DeltaVMass = step(DeltaFd*sysMass,t);

    % Calculate actual velocity in km/h
    vMass = (v0+DeltaVMass)*3.6;

    % Plot velocity response
    plot(t,vMass,'LineWidth',1.5);

    % Calculate response characteristics
    TauMass(i) = Mass(i)/b;

    InfoMass = stepinfo(DeltaFd*sysMass);

    RiseTimeMass(i) = InfoMass.RiseTime;
    SettlingTimeMass(i) = InfoMass.SettlingTime;

    % Calculate steady-state velocity (km/h)
    vssMass(i) = (v0+DeltaFd/b)*3.6;

end

% Reference velocity
plot(t,vref*3.6*ones(size(t)),'r--');

xlabel('Time (s)');
ylabel('Velocity (km/h)');
title('Effect of Vehicle Mass on Open-Loop Response');

legend('1617 kg - Driver Only', ...
       '1687 kg - Driver and Passenger', ...
       '1815 kg - Maximum Rated Loaded Mass', ...
       'Reference Velocity');

grid on;

% Display results for each loading condition
MassResults = table(Mass',TauMass',RiseTimeMass', ...
    SettlingTimeMass',vssMass', ...
    'VariableNames',{'Mass_kg','TimeConstant_s', ...
    'RiseTime_s','SettlingTime_s','FinalVelocity_kmh'})

% Plot time constant versus vehicle mass
figure(3);
plot(Mass,TauMass,'bo-','LineWidth',1.5);
xlabel('Vehicle Mass (kg)');
ylabel('Time Constant (s)');
title('Effect of Vehicle Mass on Time Constant');
grid on;


%% Effect of Vehicle Resistance

% Resistance coefficients to investigate (Ns/m)
Resistance = [0.8*b b 1.2*b];

figure(4);
hold on;

for i = 1:length(Resistance)

    % Transfer function for each resistance
    sysResistance = tf(1,[m Resistance(i)]);

    % Calculate velocity deviation
    DeltaVResistance = step(DeltaFd*sysResistance,t);

    % Calculate actual velocity in km/h
    vResistance = (v0+DeltaVResistance)*3.6;

    % Plot velocity response
    plot(t,vResistance,'LineWidth',1.5);

    % Calculate response characteristics
    TauResistance(i) = m/Resistance(i);

    InfoResistance = stepinfo(DeltaFd*sysResistance);

    RiseTimeResistance(i) = InfoResistance.RiseTime;
    SettlingTimeResistance(i) = InfoResistance.SettlingTime;

    % Calculate steady-state velocity (km/h)
    vssResistance(i) = (v0+DeltaFd/Resistance(i))*3.6;

    % Calculate steady-state error (km/h)
    essResistance(i) = vref*3.6-vssResistance(i);

end

% Reference velocity
plot(t,vref*3.6*ones(size(t)),'r--');

xlabel('Time (s)');
ylabel('Velocity (km/h)');
title('Effect of Vehicle Resistance on Open-Loop Response');

legend('Reduced Resistance (-20%)', ...
       'Baseline Resistance', ...
       'Increased Resistance (+20%)', ...
       'Reference Velocity');

grid on;

% Display results for each resistance coefficient
ResistanceResults = table(Resistance',TauResistance', ...
    RiseTimeResistance',SettlingTimeResistance', ...
    vssResistance',essResistance', ...
    'VariableNames',{'Resistance_Nsm','TimeConstant_s', ...
    'RiseTime_s','SettlingTime_s','FinalVelocity_kmh', ...
    'SteadyStateError_kmh'})

% Plot time constant versus resistance coefficient
figure(5);
plot(Resistance,TauResistance,'bo-','LineWidth',1.5);
xlabel('Resistance Coefficient (Ns/m)');
ylabel('Time Constant (s)');
title('Effect of Vehicle Resistance on Time Constant');
grid on;


%% Proportional Controller

% Desired closed-loop time constant (s)
TauCL = 1;

% Calculate proportional gain
Kp = m/TauCL-b

% Proportional controller
sysP = tf(Kp,[m b+Kp])

% Desired change in velocity (m/s)
DeltaVref = vref-v0;

% Simulation time for closed-loop system
tCL = 0:0.01:10;

% Calculate closed-loop velocity deviation
DeltaVP = step(DeltaVref*sysP,tCL);

% Calculate actual velocity (km/h)
vP = (v0+DeltaVP)*3.6;

% Calculate open-loop response over the same time
DeltaVOL = step(DeltaFd*sysOL,tCL);
vOL = (v0+DeltaVOL)*3.6;

% Compare open-loop and closed-loop responses
figure(6);
plot(tCL,vOL,'b','LineWidth',1.5);
hold on;
plot(tCL,vP,'g','LineWidth',1.5);
plot(tCL,vref*3.6*ones(size(tCL)),'r--');

xlabel('Time (s)');
ylabel('Velocity (km/h)');
title(['Open-Loop vs Proportional Controller ' ...
    '(Ideal Model)']);

legend('Open-Loop Response', ...
       'Proportional Controller', ...
       'Reference Velocity');

grid on;

% Proportional controller response characteristics
InfoP = stepinfo(DeltaVref*sysP)

% Steady-state velocity (km/h)
vssP = (v0+Kp*DeltaVref/(b+Kp))*3.6

% Steady-state error (km/h)
essP = vref*3.6-vssP

% Closed-loop characteristic root
PoleP = roots([m b+Kp])

% Calculate velocity error (m/s)
ErrorP = DeltaVref-DeltaVP;

% Calculate total requested driving force (N)
FdP = Fd0+Kp*ErrorP;

% Plot driving force versus time
figure(7);
plot(tCL,FdP,'b','LineWidth',1.5);
hold on;
plot(tCL,Fdmax*ones(size(tCL)),'r--');

xlabel('Time (s)');
ylabel('Driving Force (N)');
title('Driving Force with Proportional Controller');

legend('Requested Driving Force', ...
       'Maximum Available Driving Force');

grid on;

% Maximum requested driving force
PeakForceP = max(FdP)


%% Proportional-Integral Controller

% Integral gain for critical damping
KiCritical = (b+Kp)^2/(4*m);

% Integral gains to investigate (N/m)
KiValues = [0.5*KiCritical KiCritical 2*KiCritical];

% Simulation time
tPI = 0:0.01:30;

figure(8);
hold on;

for i = 1:length(KiValues)

    % Closed-loop PI transfer function
    sysPI = tf([Kp KiValues(i)], ...
        [m b+Kp KiValues(i)]);

    % Calculate velocity deviation
    DeltaVPI = step(DeltaVref*sysPI,tPI);

    % Calculate actual velocity (km/h)
    vPI = (v0+DeltaVPI)*3.6;

    % Plot velocity response
    plot(tPI,vPI,'LineWidth',1.5);

    % Calculate natural frequency and damping ratio
    WnPI(i) = sqrt(KiValues(i)/m);
    ZetaPI(i) = (b+Kp)/(2*sqrt(m*KiValues(i)));

    % Calculate response characteristics
    InfoPI = stepinfo(DeltaVref*sysPI);

    RiseTimePI(i) = InfoPI.RiseTime;
    SettlingTimePI(i) = InfoPI.SettlingTime;
    OvershootPI(i) = InfoPI.Overshoot;

    % Calculate steady-state velocity (km/h)
    vssPI(i) = (v0+DeltaVref)*3.6;

    % Calculate steady-state error (km/h)
    essPI(i) = vref*3.6-vssPI(i);

    % Calculate characteristic roots
    PolePI(:,i) = roots([m b+Kp KiValues(i)]);
end

% Reference velocity
plot(tPI,vref*3.6*ones(size(tPI)),'r--');

xlabel('Time (s)');
ylabel('Velocity (km/h)');
title('PI Controller - Effect of Damping');
legend('Overdamped','Critically Damped', ...
    'Underdamped','Reference Velocity');
grid on;

% Summarize PI controller results
PIResults = table(KiValues',WnPI',ZetaPI', ...
    RiseTimePI',SettlingTimePI',OvershootPI', ...
    vssPI',essPI', ...
    'VariableNames',{'Ki_Nm','NaturalFrequency_rads', ...
    'DampingRatio','RiseTime_s','SettlingTime_s', ...
    'Overshoot_percent','FinalVelocity_kmh', ...
    'SteadyStateError_kmh'})

% Display characteristic roots
PolePI


%% Comparison of Open-Loop, P and PI Controllers

% Selected integral gain (N/m)
Ki = KiCritical;

% Closed-loop PI transfer function
sysPI = tf([Kp Ki],[m b+Kp Ki]);

% Simulation time
tComp = 0:0.01:30;

% Calculate velocity deviations
DeltaVOL = step(DeltaFd*sysOL,tComp);
DeltaVP = step(DeltaVref*sysP,tComp);
DeltaVPI = step(DeltaVref*sysPI,tComp);

% Calculate actual velocities (km/h)
vOLComp = (v0+DeltaVOL)*3.6;
vPComp = (v0+DeltaVP)*3.6;
vPIComp = (v0+DeltaVPI)*3.6;

% Compare velocity responses
figure(9);
plot(tComp,vOLComp,'b','LineWidth',1.5);
hold on;
plot(tComp,vPComp,'g','LineWidth',1.5);
plot(tComp,vPIComp,'m','LineWidth',1.5);
plot(tComp,vref*3.6*ones(size(tComp)),'r--');

xlabel('Time (s)');
ylabel('Velocity (km/h)');
title('Open-Loop vs. P vs. PI Controller');
legend('Open-Loop','P Controller','PI Controller', ...
    'Reference Velocity');
grid on;


%% Comparison of P and PI Driving Forces

% Calculate velocity error (m/s)
ErrorP = DeltaVref-DeltaVP;
ErrorPI = DeltaVref-DeltaVPI;

% Calculate P controller driving force
FdPComp = Fd0+Kp*ErrorP;

% Calculate PI controller driving force
FdPIComp = Fd0+Kp*ErrorPI ...
    +Ki*cumtrapz(tComp,ErrorPI);

% Compare driving forces
figure(10);
plot(tComp,FdPComp,'g','LineWidth',1.5);
hold on;
plot(tComp,FdPIComp,'m','LineWidth',1.5);

% Maximum driving force
plot(tComp,Fdmax*ones(size(tComp)),'r--');

% Minimum driving force
plot(tComp,zeros(size(tComp)),'k--');

xlabel('Time (s)');
ylabel('Driving Force (N)');
title('P vs. PI Controller Driving Force');
legend('P Controller','PI Controller', ...
    'Maximum Driving Force','Minimum Driving Force');
grid on;

% Calculate maximum and minimum requested forces
PeakForcePI = max(FdPIComp)
MinForcePI = min(FdPIComp)


%% Effect of Road Gradient

% Open-loop disturbance transfer function
sysOLDist = tf(-1,[m b]);

% P controller disturbance transfer function
sysPDist = tf(-1,[m b+Kp]);

% PI controller disturbance transfer function
sysPIDist = tf([-1 0],[m b+Kp Ki]);

% Road gradient (%)
Gradient = 5;

% Convert road gradient to angle (rad)
theta = atan(Gradient/100);

% Calculate gravitational disturbance force (N)
Fg = m*g*sin(theta)

% Simulation time
tDist = 0:0.01:30;

% Calculate velocity deviations due to incline
DeltaVOLDist = step(Fg*sysOLDist,tDist);
DeltaVPDist = step(Fg*sysPDist,tDist);
DeltaVPIDist = step(Fg*sysPIDist,tDist);

% Plot disturbance responses
figure(11);
plot(tDist,DeltaVOLDist*3.6,'b','LineWidth',1.5);
hold on;
plot(tDist,DeltaVPDist*3.6,'g','LineWidth',1.5);
plot(tDist,DeltaVPIDist*3.6,'m','LineWidth',1.5);
plot(tDist,zeros(size(tDist)),'r--');

xlabel('Time (s)');
ylabel('Velocity Deviation (km/h)');
title('Vehicle Response to a 5% Uphill Gradient');
legend('Open-Loop','P Controller','PI Controller', ...
    'Zero Velocity Deviation');
grid on;


%% Actual Vehicle Velocity on an Incline

% Calculate actual vehicle velocities (km/h)
vOLDist = vref*3.6 + DeltaVOLDist*3.6;
vPDist = vssP + DeltaVPDist*3.6;
vPIDist = vref*3.6 + DeltaVPIDist*3.6;

% Plot actual vehicle velocities
figure(12);
plot(tDist,vOLDist,'b','LineWidth',1.5);
hold on;
plot(tDist,vPDist,'g','LineWidth',1.5);
plot(tDist,vPIDist,'m','LineWidth',1.5);

% Reference velocity
plot(tDist,vref*3.6*ones(size(tDist)),'r--');

xlabel('Time (s)');
ylabel('Velocity (km/h)');
title('Vehicle Velocity on a 5% Uphill Gradient');
legend('Open-Loop','P Controller','PI Controller', ...
    'Reference Velocity');
grid on;


%% Effect of Increasing Road Gradient

% Road gradients to investigate (%)
Gradients = [0 2.5 5 10];

% Convert gradients to angles (rad)
ThetaValues = atan(Gradients/100);

% Calculate gravitational disturbance forces (N)
FgValues = m*g*sin(ThetaValues)

% Effect of road gradient on P controller
figure(13);
hold on;

for i = 1:length(Gradients)

    % Calculate velocity deviation
    DeltaVPGrade = step(FgValues(i)*sysPDist,tDist);

    % Calculate actual velocity (km/h)
    vPGrade = vssP + DeltaVPGrade*3.6;

    % Plot velocity response
    plot(tDist,vPGrade,'LineWidth',1.5);

end

% Reference velocity
plot(tDist,vref*3.6*ones(size(tDist)),'r--');

xlabel('Time (s)');
ylabel('Velocity (km/h)');
title('P Controller - Effect of Road Gradient');
legend('0%','2.5%','5%','10%','Reference Velocity');
grid on;

% Effect of road gradient on PI controller
figure(14);
hold on;

for i = 1:length(Gradients)

    % Calculate velocity deviation
    DeltaVPIGrade = step(FgValues(i)*sysPIDist,tDist);

    % Calculate actual velocity (km/h)
    vPIGrade = (vref + DeltaVPIGrade)*3.6;

    % Plot velocity response
    plot(tDist,vPIGrade,'LineWidth',1.5);

end

% Reference velocity
plot(tDist,vref*3.6*ones(size(tDist)),'r--');

xlabel('Time (s)');
ylabel('Velocity (km/h)');
title('PI Controller - Effect of Road Gradient');
legend('0%','2.5%','5%','10%','Reference Velocity');
grid on;


%% Road Gradient Investigation Results

for i = 1:length(Gradients)

    % P controller steady-state velocity (km/h)
    vssPGrade(i) = vssP-FgValues(i)/(b+Kp)*3.6;

    % P controller steady-state error (km/h)
    essPGrade(i) = vref*3.6-vssPGrade(i);

    % PI controller velocity response
    DeltaVPIGrade = step(FgValues(i)*sysPIDist,tDist);
    vPIGrade = (vref+DeltaVPIGrade)*3.6;

    % PI controller minimum velocity (km/h)
    MinVPIGrade(i) = min(vPIGrade);

    % PI controller maximum velocity loss (km/h)
    MaxLossPIGrade(i) = vref*3.6-MinVPIGrade(i);

    % PI controller steady-state error (km/h)
    essPIGrade(i) = -FgValues(i)*dcgain(sysPIDist)*3.6;

end

% Display road gradient investigation results
GradientResults = table(Gradients',FgValues', ...
    vssPGrade',essPGrade',MinVPIGrade', ...
    MaxLossPIGrade',essPIGrade', ...
    'VariableNames',{'Gradient_percent','Fg_N', ...
    'P_FinalVelocity_kmh','P_SteadyStateError_kmh', ...
    'PI_MinVelocity_kmh','PI_MaxVelocityLoss_kmh', ...
    'PI_SteadyStateError_kmh'})


%% Maximum Road Gradient

% Calculate maximum incline angle (rad)
ThetaMax = asin((Fdmax-b*vref)/(m*g));

% Convert maximum incline angle to degrees
ThetaMaxDeg = rad2deg(ThetaMax)

% Calculate maximum road gradient (%)
GradientMax = 100*tan(ThetaMax)

% Road gradients to investigate (%)
GradientRange = 0:0.1:100;

% Convert gradients to angles (rad)
ThetaRange = atan(GradientRange/100);

% Required driving force to maintain reference velocity (N)
FdRequired = b*vref+m*g*sin(ThetaRange);

% Plot required driving force
figure(15);
plot(GradientRange,FdRequired,'b','LineWidth',1.5);
hold on;

% Maximum available driving force
plot(GradientRange,Fdmax*ones(size(GradientRange)),'r--');

% Maximum road gradient
xline(GradientMax,'g--','LineWidth',1.5);

% Intersection point
plot(GradientMax,Fdmax,'ro','MarkerSize',8);

xlabel('Road Gradient (%)');
ylabel('Driving Force (N)');
title('Required Driving Force vs. Road Gradient');
legend('Required Driving Force','Maximum Driving Force', ...
    'Maximum Road Gradient','Intersection Point', ...
    'Location','best');
grid on;


%% Simulink - Maximum Road Gradient Verification

% Road gradients to investigate (%)
GradesSim = [60 GradientMax 70];

% Simulation stop time (s)
Tsim = 600;

% Simulate each road gradient
for i = 1:length(GradesSim)

    GradeSim = GradesSim(i);

    % Run Simulink model
    SimResults(i) = sim('CruiseControlPI', ...
        'StopTime', num2str(Tsim));

end


% Plot vehicle velocity for different road gradients
figure(16);
hold on;

for i = 1:length(GradesSim)

    plot(SimResults(i).VelocitySim.Time, ...
         SimResults(i).VelocitySim.Data, ...
         'LineWidth', 1.5);

end

yline(vref*3.6,'r--','LineWidth',1.5);
xline(20,'g--','LineWidth',1.5);

xlabel('Time (s)');
ylabel('Velocity (km/h)');
title('Vehicle Velocity with Driving Force Saturation');

legend('60% Gradient', ...
       '65.1353% Gradient', ...
       '70% Gradient', ...
       'Reference Velocity', ...
       'Road Disturbance', ...
       'Location','best');

grid on;
hold off;

% Plot driving force for different road gradients
figure(17);
hold on;

for i = 1:length(GradesSim)

    plot(SimResults(i).ForceSim.Time, ...
         SimResults(i).ForceSim.Data, ...
         'LineWidth', 1.5);

end

yline(Fdmax,'r--','LineWidth',1.5);
xline(20,'g--','LineWidth',1.5);

xlabel('Time (s)');
ylabel('Driving Force (N)');
title('Driving Force with Saturation');

legend('60% Gradient', ...
       '65.1353% Gradient', ...
       '70% Gradient', ...
       'Maximum Driving Force', ...
       'Road Disturbance', ...
       'Location','best');

grid on;
hold off;


% Extract simulation results
for i = 1:length(GradesSim)

    % Final vehicle velocity (km/h)
    FinalVelocitySim(i) = ...
        SimResults(i).VelocitySim.Data(end);

    % Final driving force (N)
    FinalForceSim(i) = ...
        SimResults(i).ForceSim.Data(end);

    % Final velocity error (km/h)
    FinalErrorSim(i) = ...
        vref*3.6 - FinalVelocitySim(i);

    % Required force to maintain reference velocity (N)
    RequiredForceSim(i) = ...
        b*vref + m*g*sin(atan(GradesSim(i)/100));

    % Theoretical steady-state velocity (km/h)
    TheoreticalVelocitySim(i) = 3.6*min(vref, ...
        (Fdmax-m*g*sin(atan(GradesSim(i)/100)))/b);

end

% Display simulation results
GradientSimResults = table(GradesSim(:), ...
    RequiredForceSim(:), ...
    FinalForceSim(:), ...
    TheoreticalVelocitySim(:), ...
    FinalVelocitySim(:), ...
    FinalErrorSim(:), ...
    'VariableNames', ...
    {'Gradient_percent', ...
     'RequiredForce_N', ...
     'FinalForce_N', ...
     'TheoreticalVelocity_kmh', ...
     'FinalVelocity_kmh', ...
     'FinalError_kmh'})