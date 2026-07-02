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
        case 2
            % Exercise IV
            % <<YOUR CODE HERE>>
        otherwise
    end
end

