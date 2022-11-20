function [x_i]=dynamics(x_im1,u,h,r)
    
    s = (u(1)+u(2)) * 0.5 * h;
    d = (u(1)-u(2)) * h / r;

    x_i(1) = x_im1(1) + s * cos(x_im1(3));
    x_i(2) = x_im1(2) + s * sin(x_im1(3));
    x_i(3) = x_im1(3) + d;

end