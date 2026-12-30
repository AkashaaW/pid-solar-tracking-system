%% ================================================================
% IE3034 - PID-Based Single-Axis Solar Tracking System
%
% MATHEMATICAL MODEL BASED MATLAB SIMULATION
%
% Primary feedback:
%       LDR difference
%
%       y(t) = L_L(t) - L_R(t)
%
% Control error:
%
%       e(t) = r(t) - y(t)
%
% Normal tracking:
%
%       r(t) = 0
%
% Effective plant:
%
%       Gp(s) = Ks*Ka*Gm(s)
%
% DC motor:
%
%       Gm(s) = Kt /
%       {s[(La*s + Ra)(J*s + b) + Kt*Kb]}
%
% PID:
%
%       C(s) = Kp + Ki/s + Kd*s
%
% Encoder:
%
%       theta(t) = theta0 + 2*pi*N(t)/C
%
% IMPORTANT:
% The encoder is NOT the primary PID feedback.
% It is used to measure/monitor the actual angular position.
%
% ================================================================

clear;
clc;
close all;

%% ================================================================
% 1. MOTOR PARAMETERS
% ================================================================

Ra = 1.0;          % Armature resistance (Ohm)
La = 0.5;          % Armature inductance (H)

Kt = 0.01;         % Torque constant (N.m/A)
Kb = 0.01;         % Back-EMF constant (V.s/rad)

J  = 0.01;         % Equivalent rotational inertia (kg.m^2)
b  = 0.10;         % Equivalent viscous friction (N.m.s/rad)

% Motor-driver gain
Ka = 12;           % Effective motor-driver voltage gain (V)

% Normalised controller command limit
u_max = 1;

% Equivalent voltage limits
Vmax = Ka*u_max;
Vmin = -Vmax;

%% ================================================================
% 2. LDR SENSOR PARAMETERS
% ================================================================

% Local LDR sensitivity
%
% Delta y ~= Ks*Delta theta
%
% Units:
% ADC counts/rad

Ks = 4;

% LDR tolerance
delta_L = 20;

% Normal tracking reference
LDR_reference = 0;

%% ================================================================
% 3. ENCODER PARAMETERS
% ================================================================

% Effective encoder counts per revolution
C_encoder = 360;

% Initial angular position
theta0 = 0;         % rad

%% ================================================================
% 4. PID PARAMETERS
% ================================================================

Kp = 0.8870;
Ki = 0.00475;
Kd = 0.4744;

% Derivative filter time constant
Tf = 0.02;

%% ================================================================
% 5. DISPLAY PARAMETERS
% ================================================================

fprintf('\n');
fprintf('============================================================\n');
fprintf('SOLAR TRACKER MATHEMATICAL MODEL\n');
fprintf('============================================================\n');

fprintf('\nMotor parameters:\n');
fprintf('Ra = %.5f Ohm\n',Ra);
fprintf('La = %.5f H\n',La);
fprintf('Kt = %.5f N.m/A\n',Kt);
fprintf('Kb = %.5f V.s/rad\n',Kb);
fprintf('J  = %.5f kg.m^2\n',J);
fprintf('b  = %.5f N.m.s/rad\n',b);
fprintf('Ka = %.5f V\n',Ka);

fprintf('\nLDR parameters:\n');
fprintf('Ks = %.5f ADC counts/rad\n',Ks);
fprintf('LDR tolerance = %.2f ADC counts\n',delta_L);

fprintf('\nEncoder:\n');
fprintf('Encoder resolution = %.0f counts/revolution\n', ...
    C_encoder);

fprintf('\nPID gains:\n');
fprintf('Kp = %.8f\n',Kp);
fprintf('Ki = %.8f\n',Ki);
fprintf('Kd = %.8f\n',Kd);

%% ================================================================
% 6. DC MOTOR TRANSFER FUNCTION
% ================================================================

s = tf('s');

Gm = Kt / ...
    (s*((La*s + Ra)*(J*s + b) + Kt*Kb));

fprintf('\n');
fprintf('============================================================\n');
fprintf('DC MOTOR POSITION TRANSFER FUNCTION Gm(s)\n');
fprintf('============================================================\n');

Gm

%% ================================================================
% 7. MOTOR DRIVER MODEL
% ================================================================

G_driver = Ka;

fprintf('\n');
fprintf('Motor driver gain Ka = %.4f\n',Ka);

%% ================================================================
% 8. LDR SENSOR MODEL
% ================================================================

G_sensor = Ks;

fprintf('\n');
fprintf('LDR sensor gain = %.4f ADC/rad\n',G_sensor);

%% ================================================================
% 9. EFFECTIVE PLANT
% ================================================================

Gp = G_sensor * G_driver * Gm;

fprintf('\n');
fprintf('============================================================\n');
fprintf('EFFECTIVE PLANT Gp(s)\n');
fprintf('============================================================\n');

Gp

%% ================================================================
% 10. PID CONTROLLER
% ================================================================

C_PID = pid(Kp,Ki,Kd,Tf);

fprintf('\n');
fprintf('============================================================\n');
fprintf('PID CONTROLLER C(s)\n');
fprintf('============================================================\n');

C_PID

%% ================================================================
% 11. OPEN-LOOP SYSTEM
% ================================================================

Loop = C_PID * Gp;

fprintf('\n');
fprintf('============================================================\n');
fprintf('OPEN-LOOP TRANSFER FUNCTION L(s)\n');
fprintf('============================================================\n');

Loop

%% ================================================================
% 12. CLOSED-LOOP SYSTEM
% ================================================================

T_closed = feedback(Loop,1);

fprintf('\n');
fprintf('============================================================\n');
fprintf('CLOSED-LOOP TRANSFER FUNCTION\n');
fprintf('============================================================\n');

T_closed

%% ================================================================
% 13. CLOSED-LOOP POLES
% ================================================================

closedLoopPoles = pole(T_closed);

fprintf('\n');
fprintf('============================================================\n');
fprintf('CLOSED-LOOP POLES\n');
fprintf('============================================================\n');

disp(closedLoopPoles);

if all(real(closedLoopPoles) < 0)

    fprintf('Closed-loop result: STABLE\n');

elseif any(real(closedLoopPoles) > 0)

    fprintf('Closed-loop result: UNSTABLE\n');

else

    fprintf('Closed-loop result: MARGINALLY STABLE\n');

end

%% ================================================================
% 14. OPEN-LOOP POLE-ZERO MAP
% ================================================================

figure('Name','DC Motor Pole-Zero Map');

pzmap(Gm);

grid on;

title('DC Motor Pole-Zero Map');

%% ================================================================
% 15. OPEN-LOOP MOTOR STEP RESPONSE
% ================================================================

t_motor = 0:0.01:20;

figure('Name','DC Motor Open-Loop Response');

step(Gm,t_motor);

grid on;

title('DC Motor Open-Loop Position Response');

xlabel('Time (s)');
ylabel('\theta(t) [rad]');

%% ================================================================
% 16. EFFECTIVE PLANT STEP RESPONSE
% ================================================================

figure('Name','Effective LDR Plant');

step(Gp,t_motor);

grid on;

title('Effective Plant Response');

xlabel('Time (s)');
ylabel('LDR Difference [ADC counts]');

%% ================================================================
% 17. CLOSED-LOOP PID STEP RESPONSE
% ================================================================

figure('Name','Closed Loop PID Response');

step(T_closed,t_motor);

grid on;

title('Closed-Loop PID Response');

xlabel('Time (s)');
ylabel('LDR Difference [ADC counts]');

%% ================================================================
% 18. NON-ZERO LDR REFERENCE EXPERIMENT
% ================================================================

% A 30-degree panel-position target is used for the
% performance and angular-position analysis.

theta_target_deg = 30;

theta_target = deg2rad(theta_target_deg);

% Equivalent LDR reference:
%
% r = Ks*theta

r_test = Ks*theta_target;

t_ref = 0:0.01:20;

[y_ref,t_ref] = step(r_test*T_closed,t_ref);

figure('Name','Non-Zero LDR Reference Response');

plot(t_ref,y_ref,'LineWidth',1.5);

grid on;

xlabel('Time (s)');
ylabel('Measured LDR Difference [ADC counts]');

title('Response to Non-Zero LDR Difference Reference');

yline(r_test,'--');

legend( ...
    'Measured LDR Difference', ...
    'Reference', ...
    'Location','best');

%% ================================================================
% 19. CONTROL ERROR FOR NON-ZERO REFERENCE
% ================================================================

% Error transfer function:
%
%       E(s)/R(s)
%       =
%       1
%       -----------
%       1 + C(s)Gp(s)

T_error = feedback(1,Loop);

[e_ref,t_error] = step(r_test*T_error,t_ref);

figure('Name','LDR Control Error');

plot(t_error,e_ref,'LineWidth',1.5);

grid on;

xlabel('Time (s)');
ylabel('Control Error [ADC counts]');

title('Control Error for Non-Zero LDR Reference');

yline(delta_L,'--');
yline(-delta_L,'--');

%% ================================================================
% 20. REFERENCE TO ANGULAR POSITION MODEL
% ================================================================

% The closed-loop model gives the LDR difference.
%
%       DeltaY = Ks*DeltaTheta
%
% Therefore:
%
%       DeltaTheta = DeltaY/Ks

G_theta_from_reference = T_closed / G_sensor;

fprintf('\n');
fprintf('============================================================\n');
fprintf('REFERENCE TO ANGULAR POSITION MODEL\n');
fprintf('============================================================\n');

G_theta_from_reference

%% ================================================================
% 21. PANEL ANGLE RESPONSE
% ================================================================

[theta_ref,t_theta] = ...
    step(r_test*G_theta_from_reference,t_ref);

figure('Name','Panel Angular Position');

plot(t_theta,rad2deg(theta_ref),'LineWidth',1.5);

grid on;

xlabel('Time (s)');
ylabel('Panel Angle [degrees]');

title('Estimated Panel Angular Position');

yline(theta_target_deg,'--');

legend( ...
    'Panel Angle', ...
    '30 deg Target', ...
    'Location','best');

%% ================================================================
% 22. PERFORMANCE REQUIREMENT RESPONSE
% ================================================================

% Convert the LDR output to angular position.

[y_perf,t_perf] = ...
    step(r_test*T_closed,t_ref);

theta_perf = y_perf/G_sensor;

theta_perf_deg = rad2deg(theta_perf);

% Calculate performance information.

info_angle = stepinfo( ...
    theta_perf_deg, ...
    t_perf, ...
    theta_target_deg);

final_angle_deg = theta_perf_deg(end);

steady_state_error_deg = ...
    abs(theta_target_deg - final_angle_deg);

closedLoopPoles = pole(T_closed);

isStable = all(real(closedLoopPoles) < 0);

fprintf('\n');
fprintf('============================================================\n');
fprintf('CLOSED-LOOP PERFORMANCE - SECTION 3.9\n');
fprintf('============================================================\n');

fprintf('Target panel angle       = %.3f deg\n', ...
    theta_target_deg);

fprintf('Rise Time                = %.6f s\n', ...
    info_angle.RiseTime);

fprintf('Settling Time            = %.6f s\n', ...
    info_angle.SettlingTime);

fprintf('Peak Overshoot           = %.6f %%\n', ...
    info_angle.Overshoot);

fprintf('Peak Angle               = %.6f deg\n', ...
    info_angle.Peak);

fprintf('Peak Time                = %.6f s\n', ...
    info_angle.PeakTime);

fprintf('Final Panel Angle        = %.6f deg\n', ...
    final_angle_deg);

fprintf('Steady-State Error       = %.6f deg\n', ...
    steady_state_error_deg);

if isStable
    fprintf('Stability                = STABLE\n');
else
    fprintf('Stability                = UNSTABLE\n');
end

fprintf('\nRequirement checks:\n');

fprintf('Rise time <= 2.0 s       : %s\n', ...
    passFail(info_angle.RiseTime <= 2.0));

fprintf('Overshoot <= 10 %%         : %s\n', ...
    passFail(info_angle.Overshoot <= 10));

fprintf('Settling time <= 5.0 s   : %s\n', ...
    passFail(info_angle.SettlingTime <= 5.0));

fprintf('Steady-state error <= 2 deg: %s\n', ...
    passFail(steady_state_error_deg <= 2.0));

fprintf('Stable response          : %s\n', ...
    passFail(isStable));

%% ================================================================
% 23. PERFORMANCE PLOT
% ================================================================

figure('Name','Section 3.9 Performance Response');

plot(t_perf,theta_perf_deg,'LineWidth',1.5);

grid on;
hold on;

yline(theta_target_deg,'--');

yline(theta_target_deg + 2,':');

yline(theta_target_deg - 2,':');

xlabel('Time (s)');
ylabel('Panel Angle [degrees]');

title('Panel Position Response and \pm2 Degree Accuracy Band');

legend( ...
    'Panel Angle', ...
    'Target', ...
    '+2 deg', ...
    '-2 deg', ...
    'Location','best');

hold off;

%% ================================================================
% 24. ROOT LOCUS
% ================================================================

figure('Name','PID Root Locus');

rlocus(Loop);

grid on;

title('Root Locus of PID-Controlled Solar Tracker');

%% ================================================================
% 25. BODE PLOT AND STABILITY MARGINS
% ================================================================

figure('Name','PID Bode Plot');

margin(Loop);

grid on;

title('PID Loop Bode Plot and Stability Margins');

%% ================================================================
% 26. ENCODER MODEL
% ================================================================

% Encoder relationship:
%
%       theta(t)
%       =
%       theta0 + 2*pi*N(t)/C
%
% Therefore:
%
%       N(t)
%       =
%       C*(theta(t)-theta0)/(2*pi)

N_encoder = ...
    C_encoder*(theta_ref - theta0)/(2*pi);

encoderAngle = ...
    theta0 + ...
    (2*pi*N_encoder/C_encoder);

figure('Name','Encoder Measurement');

plot(t_theta,rad2deg(theta_ref), ...
    'LineWidth',1.5);

hold on;

plot(t_theta,rad2deg(encoderAngle), ...
    '--','LineWidth',1.2);

grid on;

xlabel('Time (s)');
ylabel('Angle [degrees]');

title('Actual Panel Angle and Encoder-Measured Angle');

legend( ...
    'Actual Angular Position', ...
    'Encoder-Estimated Position', ...
    'Location','best');

hold off;

%% ================================================================
% 27. ENCODER COUNTS
% ================================================================

figure('Name','Encoder Counts');

plot(t_theta,N_encoder,'LineWidth',1.5);

grid on;

xlabel('Time (s)');
ylabel('Encoder Counts');

title('Encoder Count Response');

%% ================================================================
% 28. LDR TOLERANCE BAND
% ================================================================

figure('Name','LDR Tolerance');

plot(t_ref,y_ref,'LineWidth',1.5);

hold on;

yline(delta_L,'--');

yline(-delta_L,'--');

yline(0,':');

grid on;

xlabel('Time (s)');
ylabel('LDR Difference [ADC counts]');

title('LDR Difference and Alignment Tolerance');

legend( ...
    'LDR Difference', ...
    '+20 ADC tolerance', ...
    '-20 ADC tolerance', ...
    'Zero difference', ...
    'Location','best');

hold off;

%% ================================================================
% 29. P / PI / PID COMPARISON
% ================================================================

% These comparisons use the same effective plant Gp(s).

C_P = Kp;

C_PI = Kp + Ki/s;

C_PID_ideal = Kp + Ki/s + Kd*s;

T_P = feedback(C_P*Gp,1);

T_PI = feedback(C_PI*Gp,1);

T_PID_ideal = feedback(C_PID_ideal*Gp,1);

figure('Name','P PI PID Comparison');

step(T_P,T_PI,T_PID_ideal,t_motor);

grid on;

title('P, PI and Ideal PID Comparison');

xlabel('Time (s)');
ylabel('LDR Difference [ADC counts]');

legend( ...
    'P', ...
    'PI', ...
    'PID', ...
    'Location','best');

%% ================================================================
% 30. MOTOR VOLTAGE RELATIONSHIP
% ================================================================

%       Va(s) = Ka U(s)
%
%       -1 <= U <= 1
%
%       -12 V <= Va <= 12 V

fprintf('\n');
fprintf('============================================================\n');
fprintf('MOTOR COMMAND LIMITS\n');
fprintf('============================================================\n');

fprintf('Normalised command range = %.2f to %.2f\n', ...
    -u_max,u_max);

fprintf('Motor voltage range      = %.2f V to %.2f V\n', ...
    Vmin,Vmax);

%% ================================================================
% 31. MODEL PARAMETERS TABLE
% ================================================================

Parameter = { ...
    'Armature resistance'; ...
    'Armature inductance'; ...
    'Torque constant'; ...
    'Back-EMF constant'; ...
    'Equivalent inertia'; ...
    'Viscous friction'; ...
    'Motor driver gain'; ...
    'LDR sensitivity'; ...
    'LDR tolerance'; ...
    'Encoder resolution'; ...
    'Kp'; ...
    'Ki'; ...
    'Kd'};

Value = [ ...
    Ra; ...
    La; ...
    Kt; ...
    Kb; ...
    J; ...
    b; ...
    Ka; ...
    Ks; ...
    delta_L; ...
    C_encoder; ...
    Kp; ...
    Ki; ...
    Kd];

Unit = { ...
    'Ohm'; ...
    'H'; ...
    'N.m/A'; ...
    'V.s/rad'; ...
    'kg.m^2'; ...
    'N.m.s/rad'; ...
    'V'; ...
    'ADC/rad'; ...
    'ADC counts'; ...
    'counts/rev'; ...
    '-'; ...
    '-'; ...
    '-'};

ModelParameters = table( ...
    Parameter,Value,Unit);

fprintf('\n');
fprintf('============================================================\n');
fprintf('MODEL PARAMETERS\n');
fprintf('============================================================\n');

disp(ModelParameters);

%% ================================================================
% 32. PERFORMANCE SUMMARY
% ================================================================

fprintf('\n');
fprintf('============================================================\n');
fprintf('MATHEMATICAL MODEL SUMMARY\n');
fprintf('============================================================\n');

fprintf('\nLDR measurement:\n');
fprintf('y(t) = L_L(t) - L_R(t)\n');

fprintf('\nControl error:\n');
fprintf('e(t) = r(t) - y(t)\n');

fprintf('\nMotor model:\n');
fprintf('Gm(s) = Kt/[s((La*s+Ra)(J*s+b)+Kt*Kb)]\n');

fprintf('\nEffective plant:\n');
fprintf('Gp(s) = Ks*Ka*Gm(s)\n');

fprintf('\nPID controller:\n');
fprintf('C(s) = Kp + Ki/s + Kd*s\n');

fprintf('\nClosed loop:\n');
fprintf('Y(s)/R(s) = C(s)Gp(s)/(1+C(s)Gp(s))\n');

fprintf('\nEncoder:\n');
fprintf('theta = theta0 + 2*pi*N/C\n');

fprintf('\nLDR alignment condition:\n');
fprintf('|e(t)| <= %.2f ADC counts\n',delta_L);

%% ================================================================
% 33. SAVE MATLAB RESULTS - SAFE LOCATION
% ================================================================

% Save in the same folder as the MATLAB script.

scriptFolder = fileparts(mfilename('fullpath'));

% If the script folder cannot be detected,
% use the current MATLAB folder.

if isempty(scriptFolder)
    scriptFolder = pwd;
end

saveFile = fullfile( ...
    scriptFolder, ...
    'Solar_Tracker_Mathematical_Model.mat');

try

    save(saveFile, ...
        'Gm', ...
        'Gp', ...
        'C_PID', ...
        'Loop', ...
        'T_closed', ...
        'T_error', ...
        'G_theta_from_reference', ...
        'Ra', ...
        'La', ...
        'Kt', ...
        'Kb', ...
        'J', ...
        'b', ...
        'Ka', ...
        'Ks', ...
        'delta_L', ...
        'C_encoder', ...
        'Kp', ...
        'Ki', ...
        'Kd', ...
        '-v7');

    fprintf('\n');
    fprintf('============================================================\n');
    fprintf('MODEL SAVED SUCCESSFULLY\n');
    fprintf('============================================================\n');

    fprintf('File location:\n');
    fprintf('%s\n',saveFile);

catch ME

    fprintf('\n');
    fprintf('============================================================\n');
    fprintf('WARNING: MODEL FILE COULD NOT BE SAVED\n');
    fprintf('============================================================\n');

    fprintf('MATLAB error:\n');
    fprintf('%s\n',ME.message);

    fprintf('\nThe simulation itself has completed.\n');
    fprintf('The saving problem does NOT affect the mathematical model.\n');

end

%% ================================================================
% 34. SAVE MODEL PARAMETERS AS CSV - SAFE LOCATION
% ================================================================

csvFile = fullfile( ...
    scriptFolder, ...
    'Solar_Tracker_Model_Parameters.csv');

try

    writetable(ModelParameters,csvFile);

    fprintf('\n');
    fprintf('Model parameter table saved successfully:\n');
    fprintf('%s\n',csvFile);

catch ME

    fprintf('\n');
    fprintf('WARNING: Parameter CSV could not be saved.\n');
    fprintf('%s\n',ME.message);

end

%% ================================================================
% 35. FINAL MESSAGE
% ================================================================

fprintf('\n');
fprintf('============================================================\n');
fprintf('MATHEMATICAL MATLAB MODEL COMPLETED\n');
fprintf('============================================================\n');

fprintf('\n');
fprintf('The model follows the mathematical formulation in Section 5.\n');

fprintf('\n');
fprintf('Primary PID feedback = LDR difference.\n');

fprintf('Encoder = angular-position measurement only.\n');

fprintf('Motor model = electrical + mechanical DC motor model.\n');

fprintf('LDR model = local linear sensor relationship.\n');

fprintf('Motor driver = effective gain Ka.\n');

fprintf('PID = proportional + integral + derivative control.\n');

fprintf('\n');
fprintf('MAT file:\n');
fprintf('%s\n',saveFile);

fprintf('\n');
fprintf('CSV file:\n');
fprintf('%s\n',csvFile);

fprintf('\n');
fprintf('Next step: implement this same model in Simulink.\n');

fprintf('============================================================\n');


%% ================================================================
% LOCAL FUNCTIONS
%
% IMPORTANT:
% All function definitions must remain at the VERY END
% of the MATLAB script.
% ================================================================

function result = passFail(condition)

    if condition
        result = 'PASS';
    else
        result = 'FAIL';
    end

end