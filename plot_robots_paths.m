function plot_robots_paths(interactive,x1,x2,x3)

    if interactive == 1
        for i=1:size(x1,2)
            hold on 
            plot(x1(1,i), x1(2,i), 'co');
            hold on
            plot(x2(1,i), x2(2,i), 'go');
            hold on
            plot(x3(1,i), x3(2,i), 'mo');
            disp('Press any key to continue.');
            pause();
        end
    else

        hold on 
        plot(x1(1,:), x1(2,:), 'co');
        hold on
        plot(x2(1,:), x2(2,:), 'go');
        hold on 
        plot(x3(1,:), x3(2,:), 'mo');

    end



end