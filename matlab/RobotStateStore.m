classdef RobotStateStore < handle
    % RobotStateStore — thread-safe aggregator for N-robot state.
    %
    % Stores the latest [x; y; theta; vx; vy] for each robot.
    % Block E's dispatcher calls .update(i, msg) from odometry callbacks
    % and .getAll() from the control loop.
    %
    % Missing robots show as NaN columns; .allReady() returns true once
    % every robot has published at least once.

    properties (Access = private)
        X      (5,:) double   % 5 × N state matrix
        seen   (1,:) logical  % per-robot seen-at-least-once
        N      (1,1) double
    end

    methods
        function obj = RobotStateStore(N)
            obj.N = N;
            obj.X = nan(5, N);
            obj.seen = false(1, N);
        end

        function update(obj, i, msg)
            % Accept nav_msgs/Odometry message. Convert quaternion → yaw.
            p = msg.pose.pose.position;
            q = msg.pose.pose.orientation;
            t = msg.twist.twist.linear;

            yaw = atan2(2*(q.w*q.z + q.x*q.y), ...
                        1 - 2*(q.y^2 + q.z^2));
            obj.X(:, i) = [p.x; p.y; yaw; t.x; t.y];
            obj.seen(i) = true;
        end

        function Xout = getAll(obj)
            Xout = obj.X;
        end

        function r = allReady(obj)
            r = all(obj.seen);
        end

        function n = numRobots(obj)
            n = obj.N;
        end
    end
end
