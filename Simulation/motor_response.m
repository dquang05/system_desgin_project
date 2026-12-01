% Analyze the continuous-time closed-loop wheel-speed step responses.
clc; clear; close all;

target_speed = 100; % RPM
s = tf('s');

% Recover each first-order plant from its ODE at two operating points.
global ul ur;
ul = 1;
K1 = motor1_tf(0, 0);
ul = 0;
a1 = -motor1_tf(0, 1);

ur = 1;
K2 = motor2_tf(0, 0);
ur = 0;
a2 = -motor2_tf(0, 1);

% Use the same gains as the sampled motor controllers in the route model.
gains1 = read_gains('pid_motor_left.m', '1');
gains2 = read_gains('pid_motor_right.m', '2');

G1 = K1 / (s + a1);
G2 = K2 / (s + a2);
T1 = feedback(pid(gains1(1), gains1(2), gains1(3)) * G1, 1);
T2 = feedback(pid(gains2(1), gains2(2), gains2(3)) * G2, 1);

% Scale the unit step to the requested speed in RPM.
t = 0:0.01:5;
[y1, t1] = step(target_speed * T1, t);
[y2, t2] = step(target_speed * T2, t);
info1 = stepinfo(T1);
info2 = stepinfo(T2);
sse1 = target_speed - target_speed * dcgain(T1);
sse2 = target_speed - target_speed * dcgain(T2);

write_results(1, target_speed, K1, a1, gains1, info1, sse1, ...
    K2, a2, gains2, info2, sse2);

figure('Name', 'Motor Speed Response', 'NumberTitle', 'off', 'Position', [100 100 800 500]);
hold on; grid on;
plot([t(1) t(end)], [target_speed target_speed], 'k--', 'LineWidth', 1.5, 'DisplayName', 'Target speed');
plot(t1, y1, 'r', 'LineWidth', 2, 'DisplayName', 'Left wheel');
plot(t2, y2, 'b', 'LineWidth', 2, 'DisplayName', 'Right wheel');
xlabel('Time (s)', 'FontWeight', 'bold');
ylabel('Speed (RPM)', 'FontWeight', 'bold');
title(sprintf('Wheel-speed step response (target %.1f RPM)', target_speed), 'FontSize', 14);
legend('Location', 'best', 'FontSize', 11);
ylim([0 target_speed*1.5]);

fileID = fopen('motor_simulation_results.txt', 'w');
if fileID == -1
    error('Could not open motor_simulation_results.txt for writing.');
end
write_results(fileID, target_speed, K1, a1, gains1, info1, sse1, ...
    K2, a2, gains2, info2, sse2);
fclose(fileID);

function gains = read_gains(file_name, index)
    % Read literal gain assignments from the route controller source.
    source = fileread(file_name);
    number = '([+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][+-]?\d+)?)';
    names = {'kp', 'ki', 'kd'};
    gains = zeros(1, numel(names));
    for i = 1:numel(names)
        pattern = ['(?m)^\s*' names{i} index '\s*=\s*' number '\s*;'];
        token = regexp(source, pattern, 'tokens', 'once');
        if ~isempty(token)
            gains(i) = str2double(token{1});
        elseif i < numel(names)
            error('Missing gain %s%s in %s.', names{i}, index, file_name);
        end
    end
end

function write_results(file_id, target, K1, a1, gains1, info1, sse1, ...
        K2, a2, gains2, info2, sse2)
    fprintf(file_id, '=== MOTOR STEP-RESPONSE RESULTS ===\n');
    fprintf(file_id, 'Target speed: %.2f RPM\n\n', target);
    write_wheel_result(file_id, 'Left', K1, a1, gains1, info1, sse1);
    fprintf(file_id, '\n');
    write_wheel_result(file_id, 'Right', K2, a2, gains2, info2, sse2);
end

function write_wheel_result(file_id, side, K, a, gains, info, sse)
    fprintf(file_id, '%s wheel\n', side);
    fprintf(file_id, 'Plant: K = %.4f, a = %.4f\n', K, a);
    fprintf(file_id, 'Controller: Kp = %.4f, Ki = %.4f, Kd = %.4f\n', gains(1), gains(2), gains(3));
    fprintf(file_id, 'Overshoot: %.2f%%\n', info.Overshoot);
    fprintf(file_id, 'Settling time: %.4f s\n', info.SettlingTime);
    fprintf(file_id, 'Steady-state error: %.4f RPM\n', sse);
end
