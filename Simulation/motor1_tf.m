function dwdt = motor1_tf(~, w)
    % Left motor speed derivative in RPM/s for the applied PWM count.
    global ul
    K = 12.05;
    a = 10.64;
    dwdt = (-a*w+K*ul);
end
