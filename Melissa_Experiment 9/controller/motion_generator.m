function [q_d, dq_d, ddq_d, x_d, dx_d, ddx_d] = motion_generator(t, params)
    q_d   = zeros(3,1);
    dq_d  = zeros(3,1);
    ddq_d = zeros(3,1);
    x_d   = zeros(3,1);
    dx_d  = zeros(3,1);
    ddx_d = zeros(3,1);

    switch params.controller
        case 0
            % Excercise I  -  Identification excitation trajectory
            % A persistently exciting motion is required so that the
            % information matrix Gamma_b has full column rank.  We use a
            % finite Fourier series (sum of harmonics) added on top of the
            % initial configuration q0.  Pure sines are used so that the
            % trajectory starts exactly at q0 with zero position offset.
            q0 = params.q0;

            wf = 2*pi*0.3;                 % fundamental frequency [rad/s]
            % Amplitudes of harmonics 1..3 for each joint [rad].  Kept small
            % so the arm stays well away from singular configurations.
            A = [ 0.20, 0.10, 0.06;        % joint 1
                  0.18, 0.09, 0.05;        % joint 2
                  0.22, 0.11, 0.05];       % joint 3
            % Phase offsets decorrelate the joint motions -> richer excitation
            phi = [ 0.0 , 0.7 , 1.4 ;
                    1.1 , 0.3 , 2.0 ;
                    2.2 , 1.6 , 0.5 ];

            for j = 1:3
                for k = 1:3
                    wk        = wf*k;
                    q_d(j)    = q_d(j)   + A(j,k)*sin(wk*t + phi(j,k));
                    dq_d(j)   = dq_d(j)  + A(j,k)*wk*cos(wk*t + phi(j,k));
                    ddq_d(j)  = ddq_d(j) - A(j,k)*wk^2*sin(wk*t + phi(j,k));
                end
            end
            q_d = q0 + q_d;                % add relative motion to q0

        case 1
            % Exercise III  -  Cartesian trajectory for the REDUNDANT
            % impedance controller (position only, x-y).  A smooth motion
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
            % Exercise IV  -  Cartesian trajectory for the FULL impedance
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

