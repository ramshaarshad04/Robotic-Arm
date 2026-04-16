function solutions = findJointAngles(x, y, z, phi)
    % Initialize solutions matrix (N x 4)
    solutions = [];
    
    % Constants extracted from the FK matrix
    L2 = 102.55;  % Link 2 length
    L3 = 102.55;  % Link 3 length
    L4 = 66.59;   % Link 4 length
    L1_z = 142.0; % Base offset
    
    % Step 1: Calculate theta1 (2 possible branches)
    % From FK: x = -R*sin(th1), y = R*cos(th1) => tan(th1) = -x/y
    theta1_vals = [atan2(-x, y), atan2(x, -y)];
    
    for i = 1:2
        th1 = theta1_vals(i);
        
        % Step 2: Calculate radial (r_bar) and vertical (z_bar) decoupling
        % From FK Z-axis: z = L1_z + L2*cos(th2) + L3*cos(th2+th3) + L4*cos(phi)
        z_bar = z - L1_z - L4 * cos(phi);
        
        % Decouple the wrist radius.
        % We check which component (sin or cos) is larger to avoid division by zero.
        if abs(sin(th1)) > abs(cos(th1))
            % Since x = -R*sin(th1), R = -x/sin(th1)
            r_bar = -x / sin(th1) - L4 * sin(phi);
        else
            % Since y = R*cos(th1), R = y/cos(th1)
            r_bar = y / cos(th1) - L4 * sin(phi);
        end
        
        % Step 3: Calculate theta3
        % u = cos(theta3) using the Law of Cosines
        u = (r_bar^2 + z_bar^2 - L2^2 - L3^2) / (2 * L2 * L3);
        
        if abs(u) > 1
            % If |u| > 1, the point is outside the manipulator's reach for this branch
            continue;
        end
        
        % Two solutions for theta3 per theta1 (+sqrt and -sqrt)
        for sign_val = [1, -1]
            th3 = atan2(sign_val * sqrt(1 - u^2), u);
            
            % Step 4: Calculate theta2
            % From expanding r_bar = L2*sin(th2) + L3*sin(th2+th3)
            % and z_bar = L2*cos(th2) + L3*cos(th2+th3)
            C = L2 + L3 * cos(th3);
            S = L3 * sin(th3);
            
            % Algebraic solution for sin(th2) and cos(th2)
            sin_th2 = (C * r_bar - S * z_bar) / (C^2 + S^2);
            cos_th2 = (S * r_bar + C * z_bar) / (C^2 + S^2);
            
            th2 = atan2(sin_th2, cos_th2);
            
            % Step 5: Calculate theta4
            % Since phi = theta2 + theta3 + theta4
            th4 = phi - th2 - th3;
            
            % Store the found solution row: [theta1, theta2, theta3, theta4]
            solutions = [solutions; th1, th2, th3, th4];
        end
    end
end