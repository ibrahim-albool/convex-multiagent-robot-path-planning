clc

x_c_ref = generate_ref([x1;x2;x3]);
[n_of_vectors,N] = size(x_c_ref);
n_of_vectors = n_of_vectors/3;

h = 0.1;
r = 0.1;
tsim = 5;
C = eye(3);
Q = C'*C*0.5;
R = eye(2)*1;

for n=1:n_of_vectors
    [x_nonlinear(:,:,n),x_linearized(:,:,n)]=linearize_and_lqr_control_robot(x_c_ref(3*n-2:3*n,:),h,r,tsim,Q,R);
end


plot_robots_motion(x_nonlinear,x_linearized);

