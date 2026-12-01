function [int_er, vr, pre_nr] = pid_motor_right(er1r, wr, pre_nr, int_er)
    % Apply one control step to the right motor model.
    global ur;
    kp2 = 1.2452;
    ki2 = 13.6563;
    kd2 = 0.0;

    r = 40;
    tsamppid = 0.03;

    % The motor model uses RPM, while the command arrives in rad/s.
    er2r = er1r;
    er1r = wr * 30 / pi - pre_nr; 
    int_er = int_er + er1r * tsamppid; 
    der_er = (er1r - er2r)/ tsamppid; 
    ur = kp2*er1r + ki2*int_er + kd2 * der_er;
    if ur > 255 
        ur = 255;
    end
    if ur < 0 
        ur = 0;
    end
    [~, y] = ode45(@motor2_tf, [0 tsamppid], pre_nr);
    pre_nr = y(end, 1);
    vr = pre_nr*pi/30*r;
end
