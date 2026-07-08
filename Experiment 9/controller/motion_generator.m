function [q_d, dq_d, ddq_d, x_d, dx_d, ddx_d] = motion_generator(t, params)
    q_d   = zeros(3,1);
    dq_d  = zeros(3,1);
    ddq_d = zeros(3,1);
    x_d   = zeros(3,1);
    dx_d  = zeros(3,1);
    ddx_d = zeros(3,1);

    switch params.controller
        case 0
            % Exercise I: Fourier-series excitation trajectory
            L      = 4;                 % number of harmonics
            wf     = 2*pi/2.5;            % fundamental frequency (2.5 s period)
        
            % amplitude coefficients [joint x harmonic], hand-tuned
            a = [0.35 0.15 0.05 0.02;   % joint 1
                 0.25 0.10 0.04 0.02;   % joint 2
                 0.20 0.08 0.03 0.01];  % joint 3
            b = [0.20 0.10 0.04 0.01;
                 0.15 0.08 0.03 0.01;
                 0.10 0.05 0.02 0.01];
        
            q_d   = params.q0;
            dq_d  = zeros(3,1);
            ddq_d = zeros(3,1);
        
            for i = 1:3
                for l = 1:L
                    w = l*wf;
                    q_d(i)   = q_d(i)   + a(i,l)/w*sin(w*t) - b(i,l)/w*(cos(w*t)-1);
                    dq_d(i)  = dq_d(i)  + a(i,l)*cos(w*t) + b(i,l)*sin(w*t);
                    ddq_d(i) = ddq_d(i) - a(i,l)*w*sin(w*t) + b(i,l)*w*cos(w*t);
                end
            end
            

        case 1
            % Exercise III
            % Implement a simple trajectory that the impedance controller is 
            % supposed to follow (e.g. a sinusoidal motion)
            % <<YOUR CODE HERE>>
            % A smooth motion
            % around the initial end-effector position.  The y-component
            % folds the arm slightly (minus sign) so the configuration stays
            % well away from the stretched (singular) configuration q2 -> 0.
            x0 = planar3R_fkin_R(params.q0, params);   % nominal EE position [2x1]

            w  = 2*pi*0.25;                % motion frequency [rad/s]
            Ax = 0.05;   Ay = 0.05;        % amplitudes [m]

            x_d   = [ x0(1) + Ax*sin(w*t);
                      x0(2) - Ay*(1 - cos(w*t));
                      0 ];
            dx_d  = [  Ax*w*cos(w*t);
                      -Ay*w*sin(w*t);
                       0 ];
            ddx_d = [ -Ax*w^2*sin(w*t);
                      -Ay*w^2*cos(w*t);
                       0 ];
        case 2
            % Exercise IV
            % <<YOUR CODE HERE>>
            % controller (x, y and orientation phi).  Sinusoidal position
            % plus a small orientation sweep of the end-effector.
            x0 = planar3R_fkin(params.q0, params);     % nominal EE pose [x;y;phi]

            w    = 2*pi*0.25;              % motion frequency [rad/s]
            Ax   = 0.05;   Ay = 0.05;      % position amplitudes [m]
            Aphi = 0.20;                   % orientation amplitude [rad]

            % As in Exercise III the y-component folds the arm (minus sign)
            % to keep the configuration away from the singular q2 -> 0.
            x_d   = [ x0(1) + Ax*sin(w*t);
                      x0(2) - Ay*(1 - cos(w*t));
                      x0(3) + Aphi*sin(w*t) ];
            dx_d  = [  Ax*w*cos(w*t);
                      -Ay*w*sin(w*t);
                       Aphi*w*cos(w*t) ];
            ddx_d = [ -Ax*w^2*sin(w*t);
                      -Ay*w^2*cos(w*t);
                      -Aphi*w^2*sin(w*t) ];
        otherwise
    end
end

