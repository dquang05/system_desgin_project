function dq = dynamic_tf(~, q)
    % Pose derivatives for q = [x_mm; y_mm; heading_rad].
    global v_input w_input
    dq = [cos(q(3)) * v_input; sin(q(3)) * v_input; w_input];
end
