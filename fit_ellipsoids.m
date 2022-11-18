function [As,bs] = fit_ellipsoids(obs_lst1,obs_lst2,obs_lst3,radius_factor)
% fit the mininmum three ellipsoids on the obs_set which should contain
% three sets of obstacles that are randomly generated. 
% Returns 
%   As: 6x2 three vertically stacked square matrices
%   bs: 6x1 three vertically stacked 2x1 b matrices
    cvx_begin
        variable A(6,2)
        variable b(6)
        minimize( -log_det( A(1:2,:) ) -log_det( A(3:4,:) ) -log_det( A(5:6,:) ))
        subject to
            norms( A(1:2,:) * obs_lst1 + b(1:2) * ones( 1, size(obs_lst1,2) ), 2, 1 ) <= radius_factor;
            norms( A(3:4,:) * obs_lst2 + b(3:4) * ones( 1, size(obs_lst2,2) ), 2, 1 ) <= radius_factor;
            norms( A(5:6,:) * obs_lst3 + b(5:6) * ones( 1, size(obs_lst3,2) ), 2, 1 ) <= radius_factor;
    cvx_end
    As = A;
    bs = b;

end
