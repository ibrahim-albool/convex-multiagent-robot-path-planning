function [obstacles] = generate_obstacles(n_each)
    
    A1 =    [ 1.4663   -1.0039
            -1.0039    1.4076];
    b1 =    [-0.4831
             -0.2695];

    A2 = [1.4663   -1.0039
         -1.0039    1.4076];

    b2 = [1.5248
         -3.0848];

    A3 =[2.6795    0.0965
        0.0965    0.7010];

    b3 =[-12.4393
        -2.2382];


    data = rand([2,n_each*3]).*[2*pi;1];
    data = [ data(2,:).*cos(data(1,:)); data(2,:).*sin(data(1,:))];
    ellipse1_obs  = inv(A1) * [ data(1,1:n_each) - b1(1) ; data(2,1:n_each) - b1(2) ];
    ellipse2_obs  = inv(A2) * [ data(1,n_each+1:2*n_each) - b2(1) ; data(2,n_each+1:2*n_each) - b2(2) ];
    ellipse3_obs  = inv(A3) * [ data(1,2*n_each+1:3*n_each) - b3(1) ; data(2,2*n_each+1:3*n_each) - b3(2) ];

    obstacles = [ellipse1_obs ellipse2_obs ellipse3_obs];
    
    % shuffling the data to demonestrate the clusturing capability
    rand_pos = randperm(size(obstacles,2));
    
    obstacles = obstacles(:,rand_pos);

end