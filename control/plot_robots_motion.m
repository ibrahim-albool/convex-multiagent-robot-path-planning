function plot_robots_motion(x_nonlinear,x_linearized)

    hold on
    plot(x_nonlinear(1,:,1),x_nonlinear(2,:,1),'c','LineWidth',3);
    hold on
    plot(x_nonlinear(1,:,2),x_nonlinear(2,:,2),'g','LineWidth',3);
    hold on
    plot(x_nonlinear(1,:,3),x_nonlinear(2,:,3),'m','LineWidth',3);

    hold on
    plot(x_linearized(1,:,1),x_linearized(2,:,1),'k--','LineWidth',2);
    hold on 
    plot(x_linearized(1,:,2),x_linearized(2,:,2),'k--','LineWidth',2);
    hold on 
    plot(x_linearized(1,:,3),x_linearized(2,:,3),'k--','LineWidth',2);

end