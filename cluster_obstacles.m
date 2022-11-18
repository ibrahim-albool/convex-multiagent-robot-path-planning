function [obs_lst1,obs_lst2,obs_lst3]=cluster_obstacles(obstacles,useDBSCAN)
    
        best_idx = 1;
        best_diff = 10;
        best_eps = 0.5;
        if useDBSCAN == 1
            disp('Clustering using DBSCAN');
            for eps=[0.5:0.05:0.95]
                idx = dbscan(obstacles',eps,5);
                if abs(sum(idx)/2.0 - size(obstacles,2)) < best_diff
                    best_diff = abs(sum(idx)/2.0 - size(obstacles,2));
                    best_eps = eps;
                    best_idx = idx;
                end
            end
        else
            disp('Clustering Using KMEANS')
            idx = kmeans(obstacles',3);
        end
        
    disp(['Success Epsilon of DBSCAN = ', num2str(best_eps)]);

    obs_lst1 = obstacles(:,best_idx'==1);
    obs_lst2 = obstacles(:,best_idx'==2);
    obs_lst3 = obstacles(:,best_idx'==3);

end


