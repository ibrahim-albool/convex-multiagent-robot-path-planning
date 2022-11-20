function [x_histn,x_hist]=linearize_and_lqr_control_robot(x_ref,h,r,tsim,Q,R)
    N = tsim/h;

    x_e_k = [0.001;0.001;0.001];
    x_hist(:,1) = x_e_k+x_ref(:,1);
    u= [0;0];
    [F,G] = djacobians(u,x_hist(3,1),r,h);

    [K,S,e] = dlqr(F,G,Q,R);
    x_histn(:,1) = x_hist(:,1);

    for k=2:N
        x_e_km1 = x_hist(:,k-1)-x_ref(:,k-1);
        %non-linear model simulate
        x_histn(:,k)=dynamics(x_hist(:,k-1),u,h,r);
        
        %linearized model the deviation from the reference trajectory.
        u_e = -K*x_e_km1;
        x_e_k = F*x_e_km1+G*u_e;
        x_hist(:,k) = x_e_k + x_ref(:,k);

        u = -K*x_hist(:,k);
        %discrete jacombian. Linearize around the new state that resulted
        %form the linearized model simulation.
        [F,G] = djacobians(u,x_hist(3,k),r,h);
        
        %Discrete LQR
        [K,S,e] = dlqr(F,G,Q,R);

    end
    
end



