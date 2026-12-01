function dwdt = motor2_tf(~, w)
    % Right motor speed derivative in RPM/s for the applied PWM count.
    global ur
    K = 9.866;
    a = 8.922;
    dwdt = (-a*w+K*ur);
end
