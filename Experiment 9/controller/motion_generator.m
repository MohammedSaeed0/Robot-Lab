function [q_d, dq_d, ddq_d, x_d, dx_d, ddx_d] = motion_generator(t, params)
    q_d   = zeros(3,1);
    dq_d  = zeros(3,1);
    ddq_d = zeros(3,1);
    x_d   = zeros(3,1);
    dx_d  = zeros(3,1);
    ddx_d = zeros(3,1);

    switch params.controller
        case 0
            % Excercise I
            % Devise a suitable motion for the robot in order to identify its
            % base parameters
            % <<YOUR CODE HERE>>
            % Use the following initial joint position as a tested basis, just
            % add it to a relative motion
            %  q0 = params.q0
            %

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

