function show_obstacles_and_ellipsoids(As,bs,obstacles)



    angles   = linspace( 0, 2 * pi, 200 );

    ellipse  = inv(As(1:2,:)) * [ cos(angles) - bs(1) ; sin(angles) - bs(2) ];
    hold on
    plot( ellipse(1,:), ellipse(2,:), 'b-' );

    ellipse  = inv(As(3:4,:)) * [ cos(angles) - bs(3) ; sin(angles) - bs(4) ];
    hold on
    plot( ellipse(1,:), ellipse(2,:), 'b-' );

    ellipse  = inv(As(5:6,:)) * [ cos(angles) - bs(5) ; sin(angles) - bs(6) ];
    hold on
    plot( ellipse(1,:), ellipse(2,:), 'b-' );

    hold on
    plot( obstacles(1,:), obstacles(2,:), 'ro');

end