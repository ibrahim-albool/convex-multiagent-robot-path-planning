function [x1,v1,a1,x2,v2,a2,x3,v3,a3]=optimize_robots_path(As,bs,xi1,xf1,xi2,xf2,xi3,xf3,h,T,robot_obs_clearance,robot_robot_clearance,spd_limit)


    N = T/h ;


    v0=[0;0];
    vf=[0;0];

    a0=[0;0];
    af=[0;0];

    x1 = zeros(2,N);
    x2 = zeros(2,N);
    x3 = zeros(2,N);
    v1 = x1;
    v2 = x1;
    v3 = x1;
    a1 = x1;
    a2 = x1;
    a3 = x1;

    x1(1,:) = linspace(xi1(1),xf1(1),N);
    x1(2,:) = linspace(xi1(2),xf1(2),N);

    x2(1,:) = linspace(xi2(1),xf2(1),N);
    x2(2,:) = linspace(xi2(2),xf2(2),N);

    x3(1,:) = linspace(xi3(1),xf3(1),N);
    x3(2,:) = linspace(xi3(2),xf3(2),N);


    x_hist1(:,:,1) = x1;
    v_hist1(:,:,1) = v1;
    a_hist1(:,:,1) = a1;

    x_hist2(:,:,1) = x2;
    v_hist2(:,:,1) = v2;
    a_hist2(:,:,1) = a2;

    x_hist3(:,:,1) = x3;
    v_hist3(:,:,1) = v3;
    a_hist3(:,:,1) = a3;

    for i=2:10
        cvx_begin 

            variables s1 s2 s3
            variables x1(2,N);
            variables a1(2,N);
            variables v1(2,N);

            variables x2(2,N);
            variables a2(2,N);
            variables v2(2,N);

            variables x3(2,N);
            variables a3(2,N);
            variables v3(2,N);

            minimize(s1+s2+s3) 

            subject to
            x1(:,1) == xi1;
            x1(:,N) == xf1;

            x2(:,1) == xi2;
            x2(:,N) == xf2;

            x3(:,1) == xi3;
            x3(:,N) == xf3;

            v1(:,1) == v0;
            v1(:,N) == vf;

            v2(:,1) == v0;
            v2(:,N) == vf;

            v3(:,1) == v0;
            v3(:,N) == vf;

            a1(:,1) == a0;
            a1(:,N) == af;

            a2(:,1) == a0;
            a2(:,N) == af;

            a3(:,1) == a0;
            a3(:,N) == af;
                for k=2:N
                    x1(:,k) == x1(:,k-1) + v1(:,k-1)
                    v1(:,k) == 0.5*v1(:,k-1) + a1(:,k-1)

                    x2(:,k) == x2(:,k-1) + v2(:,k-1)
                    v2(:,k) == 0.5*v2(:,k-1) + a2(:,k-1)

                    x3(:,k) == x3(:,k-1) + v3(:,k-1)
                    v3(:,k) == 0.5*v3(:,k-1) + a3(:,k-1)
                    

                    %ellipsoid
                    (As(1:2,:)*x_hist1(:,k-1,i-1)+bs(1:2))'*(As(1:2,:)*x1(:,k-1)+bs(1:2)) >= norm(As(1:2,:)*x_hist1(:,k-1,i-1)+bs(1:2),2)*robot_obs_clearance

                    (As(3:4,:)*x_hist1(:,k-1,i-1)+bs(3:4))'*(As(3:4,:)*x1(:,k-1)+bs(3:4)) >= norm(As(3:4,:)*x_hist1(:,k-1,i-1)+bs(3:4),2)*robot_obs_clearance

                    (As(5:6,:)*x_hist1(:,k-1,i-1)+bs(5:6))'*(As(5:6,:)*x1(:,k-1)+bs(5:6)) >= norm(As(5:6,:)*x_hist1(:,k-1,i-1)+bs(5:6),2)*robot_obs_clearance


                    (As(1:2,:)*x_hist2(:,k-1,i-1)+bs(1:2))'*(As(1:2,:)*x2(:,k-1)+bs(1:2)) >= norm(As(1:2,:)*x_hist2(:,k-1,i-1)+bs(1:2),2)*robot_obs_clearance

                    (As(3:4,:)*x_hist2(:,k-1,i-1)+bs(3:4))'*(As(3:4,:)*x2(:,k-1)+bs(3:4)) >= norm(As(3:4,:)*x_hist2(:,k-1,i-1)+bs(3:4),2)*robot_obs_clearance

                    (As(5:6,:)*x_hist2(:,k-1,i-1)+bs(5:6))'*(As(5:6,:)*x2(:,k-1)+bs(5:6)) >= norm(As(5:6,:)*x_hist2(:,k-1,i-1)+bs(5:6),2)*robot_obs_clearance


                    (As(1:2,:)*x_hist3(:,k-1,i-1)+bs(1:2))'*(As(1:2,:)*x3(:,k-1)+bs(1:2)) >= norm(As(1:2,:)*x_hist3(:,k-1,i-1)+bs(1:2),2)*robot_obs_clearance

                    (As(3:4,:)*x_hist3(:,k-1,i-1)+bs(3:4))'*(As(3:4,:)*x3(:,k-1)+bs(3:4)) >= norm(As(3:4,:)*x_hist3(:,k-1,i-1)+bs(3:4),2)*robot_obs_clearance

                    (As(5:6,:)*x_hist3(:,k-1,i-1)+bs(5:6))'*(As(5:6,:)*x3(:,k-1)+bs(5:6)) >= norm(As(5:6,:)*x_hist3(:,k-1,i-1)+bs(5:6),2)*robot_obs_clearance




                    
                    (x_hist1(:,k-1,i-1)-x_hist2(:,k-1,i-1))'*(x1(:,k-1)-x2(:,k-1)) >= norm(x_hist1(:,k-1,i-1)-x_hist2(:,k-1,i-1),2)*robot_robot_clearance

                    (x_hist1(:,k-1,i-1)-x_hist3(:,k-1,i-1))'*(x1(:,k-1)-x3(:,k-1)) >= norm(x_hist1(:,k-1,i-1)-x_hist3(:,k-1,i-1),2)*robot_robot_clearance

                    (x_hist2(:,k-1,i-1)-x_hist3(:,k-1,i-1))'*(x2(:,k-1)-x3(:,k-1)) >= norm(x_hist2(:,k-1,i-1)-x_hist3(:,k-1,i-1),2)*robot_robot_clearance


                    norm(a1(:,k-1),2) <= s1
                    norm(a2(:,k-1),2) <= s2
                    norm(a3(:,k-1),2) <= s3

                end


        cvx_end

        x_hist1(:,:,i) = x1;
        v_hist1(:,:,i) = v1;
        a_hist1(:,:,i) = a1;

        x_hist2(:,:,i) = x2;
        v_hist2(:,:,i) = v2;
        a_hist2(:,:,i) = a2;

        x_hist3(:,:,i) = x3;
        v_hist3(:,:,i) = v3;
        a_hist3(:,:,i) = a3;

        if norm(x_hist1(:,:,i)-x_hist1(:,:,i-1),2)< 1e-6 && norm(x_hist2(:,:,i)-x_hist2(:,:,i-1),2)< 1e-6 && norm(x_hist3(:,:,i)-x_hist3(:,:,i-1),2)< 1e-6
            break
        end


    end


end