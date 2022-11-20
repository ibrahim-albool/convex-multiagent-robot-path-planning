function [x_c_ref] = generate_ref(x_ref)

    diff_vector = diff(x_ref,1,2);
    [n_of_vectors,N] = size(x_ref);
    n_of_vectors = n_of_vectors/2;
    x_c_ref = zeros(n_of_vectors*3,N);
    diff_vector_w_eps = diff_vector+eps;

    for i=1:n_of_vectors
        x_c_ref(3*i-2:3*i-1,:) = x_ref(2*i-1:2*i,:);
        non_zero = diff_vector(:,sum(abs(diff_vector(2*i-1:2*i,:)),1)>0);
        first_non_zero = non_zero(:,1);
        x_c_ref(3*i,1) = atan(first_non_zero(2)/first_non_zero(1));
        x_c_ref(3*i,2:N) = atan(diff_vector_w_eps(2*i,:)./diff_vector_w_eps(2*i-1,:));
    end

end
