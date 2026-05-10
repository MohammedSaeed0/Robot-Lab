% =========================================================================
% Author: Fernando Diaz Ledezma, fernando.diaz@tum.de, 2019-11            =
% (c) Lehrstuhl für Robotik und Systemintelligenz, TUM                    =
% =========================================================================

function C_b = RMIC_regressor_base_matrix(q,dq,ddq,constPar)
    
    % Extract values of joint angles, velocities, and accelerations
    q1   = q(1);
    q2   = q(2);
    dq1  = dq(1);
    dq2  = dq(2);
    ddq1 = ddq(1);
    ddq2 = ddq(2);
    
    % This is an example of how to use the structure array 'constPar'
    % l1   = constPar.kinParamL2(1);
    % g    = constPar.g;

    % Extract value of grav constant as needed in C_b
    g = constPar.g;

    % Creat C_b matrix based on extracted values above (q , dq , ddq , g)
    C_b = [ddq1, g*cos(q1), -g*sin(q1), ddq1+ddq2, g*cos(q1+q2) - dq2*(sin(q2)*(dq1+dq2) + dq1*sin(q2)) + 2*ddq1*cos(q2) + ddq2*cos(q2), -dq2*(cos(q2)*(dq1+dq2) + dq1*cos(q2)) - g*sin(q1+q2) - 2*ddq1*sin(q2) - ddq2*sin(q2);
           0,    0,          0,          ddq1+ddq2, g*cos(q1+q2) + ddq1*cos(q2) - dq1*dq2*sin(q2) + dq1*sin(q2)*(dq1+dq2),                  dq1*cos(q2)*(dq1+dq2) - ddq1*sin(q2) - g*sin(q1+q2) - dq1*dq2*cos(q2)]; % <<YOUR CODE HERE>>

    if(isempty(C_b))
        error('Regressor matrix C_b is empty!')
    end 
    
end
