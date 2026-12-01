function [wl, wr] = tracking_line(err, pre_err, sample_time)
    % Convert lateral error (mm) into wheel-speed commands (rad/s).
    kp = 0.045;
    kd = 0.0010;
    forward_speed = 500; % mm/s
    wheel_radius = 40;   % mm
    track_width = 246;   % mm

    error_rate = (err - pre_err) / sample_time;
    yaw_rate = kp * err + kd * error_rate;
    wl = (forward_speed - yaw_rate * track_width / 2) / wheel_radius;
    wr = (forward_speed + yaw_rate * track_width / 2) / wheel_radius;
end
