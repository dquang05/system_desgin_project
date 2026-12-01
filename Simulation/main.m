%% Initialize the route simulation
clc;
clear all;
close all;
global v_input w_input;
%% Map
plot_track;
hold on
xlim([-3100,100]);
ylim([-200,1650]);
grid on
%% Vehicle geometry in millimeters
b = 246;                            % Track width between the drive wheels
d = 176;                            % Sensor-array center ahead of the axle
%% Initial setup
xM(1) = 0;                          % Horizontal position of the center of the 2 driving wheels (Vehicle's center)
yM(1) = 0;                          % Vertical position of the center of the 2 driving wheels (Vehicle's center)
phi(1) = pi;                        % Deflection angle of the center of the 2 driving wheels
pre_pos = [xM(1); yM(1); phi(1)];
xC(1)=xM(1) + d*cos(phi(1));        % Horizontal coordinates of the center of the sensor array (Tracking point)
yC(1)=yM(1) + d*sin(phi(1));        % Vertical coordinates of the center of the sensor array (Tracking point)
%% Modeling
h1 = plot(1,1, 'black');
h2 = plot(1,1, 'black');    
h3 = plot(1,1, 'black');
obit = animatedline('color',[0.4660 0.6740 0.1880],'LineWidth',2);
%% Steering state
pre_err = 0;
%% PID for motors
% Left motor
pre_nl = 0;
er1l = 0;
int_el = 0;
% Right motor
pre_nr = 0;
er1r = 0;
int_er = 0;
%% Initial constant
color = 0;
tsampsys = 0.2;                     % Nominal steering sample period (s)
tsamppid = 0.03;                    % Motor and kinematic integration step (s)
line = 1;
motor_steps = max(1, round(tsampsys/tsamppid));
%% Line tracking
for i =1:200
    t(i)=i*tsampsys;
    % Measure lateral error along the sensor-array axis.
    [line, e(i), stop, color] = get_e2(line, xC(i), yC(i), phi(i), color);
    fprintf('Step %d: e2 = %.2f', i, e(i));
    if (stop == 1)
        break;
    end
    % Convert the steering command to angular targets in rad/s.
    [wl(i), wr(i)] = tracking_line(e(i), pre_err, tsampsys);
    for j=1:motor_steps
        % Integrate each motor model with the current wheel target.
        [int_el, vl(i), pre_nl] = pid_motor_left(er1l, wl(i), pre_nl, int_el);
        [int_er, vr(i), pre_nr] = pid_motor_right(er1r, wr(i), pre_nr, int_er);
        % Convert wheel speeds to body velocity (mm/s) and yaw rate (rad/s).
        v_input=(vl(i)+vr(i))/2;
        w_input=(vr(i)-vl(i))/b;
        [~,y] = ode45(@dynamic_tf,[0 tsamppid],pre_pos);
        xM(i+1)= y(length(y),1);
        yM(i+1)= y(length(y),2);
        phi(i+1)= y(length(y),3);
        pre_pos=[ xM(i+1); yM(i+1); phi(i+1)];
        xC(i+1) = xM(i+1) + d*cos(phi(i+1));
        yC(i+1) = yM(i+1) + d*sin(phi(i+1));
        fprintf('Step %d: xC = %.2f, yC = %.2f, phi = %.2f\n', i, xC(i), yC(i), phi(i));
        % Plot coordinate and trajectory of robot
        delete(h1);
        delete(h2);
        delete(h3);
        xs = linspace(xC(i) + d*sin(phi(i)-pi/2), xC(i) + 0*d*sin(phi(i)-pi/2),2);
        ys = linspace(yC(i) - d*cos(phi(i)-pi/2), yC(i) - 0*d*cos(phi(i)-pi/2),2);
        xa = linspace(xC(i) - 80*sin(phi(i)), xC(i) + 80*sin(phi(i)),2);
        ya = linspace(yC(i) + 80*cos(phi(i)), yC(i) - 80*cos(phi(i)),2);

        h1=plot(xs, ys, 'red','LineWidth',2);
        h2 = rectangle('Position',[xM(i)-110, yM(i)-110, 220, 220], 'Curvature',[1,1], 'EdgeColor','black','LineWidth',1);
        h3=plot(xa, ya, 'blue','Linewidth',2);
        addpoints(obit,xC(i), yC(i));
        drawnow;
    end
    pre_err = e(i);
end
%% Graph of kinematic data, linear velocity, angular velocity, sensor error
vl(1) = 0; vr(1) = 0;
wl(1) = 0; wr(1) = 0;
vl(i) = 0; vr(i) = 0;
wl(i) = 0; wr(i) = 0;
rad_per_sec_to_rpm = 30 / pi;
xlabel('mm');
xlim([-3100,100]);
ylim([-200,1650]);
title('AGV trajectory');
figure();
plot(t,e);
hold on;
y=zeros(1,length(t));
plot(t,y,'r');
grid on;
xlabel('Time (s)');
ylabel('Sensor-array lateral offset (mm)');
title('Line-tracking error');
figure();
plot(t,wl * rad_per_sec_to_rpm);
hold on;
plot(t,wr * rad_per_sec_to_rpm);
grid on;
legend('Left wheel', 'Right wheel');
xlabel('Time (s)');
ylabel('Target speed (RPM)');
title('Wheel-speed targets');
figure();
plot(t,vl);
hold on;
plot(t,vr);
grid on;
legend('Left wheel', 'Right wheel');
xlabel('Time (s)');
ylabel('Speed (mm/s)');
title('Simulated wheel speeds');
ylim([0 900]);

%% Export route metrics
fileID = fopen('main_simulation_results.txt', 'w');
if fileID == -1
    error('Could not open main_simulation_results.txt for writing.');
end
rms_error = rms(e);
[max_error, max_idx] = max(abs(e));
time_max_error = t(max_idx);
zero_crossings = sum(e(1:end-1) .* e(2:end) < 0);
IAE = sum(abs(e)) * tsampsys; % Integral of absolute error in mm*s

fprintf(fileID, '=== ROUTE SIMULATION RESULTS ===\n');
fprintf(fileID, 'Simulated duration: %.2f s\n', t(end));
fprintf(fileID, 'RMS lateral error: %.4f mm\n', rms_error);
fprintf(fileID, 'Integral of absolute error: %.4f mm*s\n', IAE);
fprintf(fileID, 'Line-center crossings: %d\n', zero_crossings);
fprintf(fileID, 'Peak absolute lateral error: %.4f mm\n', max_error);
fprintf(fileID, 'Time of peak lateral error: %.2f s\n', time_max_error);
fclose(fileID);
