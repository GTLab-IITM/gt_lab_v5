function plot_trajectories_live(algorithmName, varargin)
% plot_trajectories_live(algorithmName)
% plot_trajectories_live(algorithmName, 'record', false)
% plot_trajectories_live(algorithmName, 'plot', false)
%
% v4 failsafe: same entry point as v3, but with backstepping reference
% tracking architecture instead of FB-lin.
%
% v3 -> v4 failsafe differences:
%   - Algorithm output U is no longer published as /tb3_i/u.
%   - Instead, U is treated as commanded velocity for a virtual
%     particle Z = [zx, zy, zvx, zvy] per robot.
%   - The outer layer (this function) integrates Z forward each
%     tick and publishes the reference state per robot on
%     /tb3_i/reference (std_msgs/Float64MultiArray, 6 elements:
%     [zx, zy, zvx, zvy, ax, ay]).
%   - The backstepping_tracker ROS node per robot consumes
%     /tb3_i/reference and publishes /tb3_i/cmd_vel.
%   - Algorithm signature is UNCHANGED -- the algorithm sees the
%     virtual particle state Z as if it were the real state X.
%   - U is saturated in MATLAB before integrating Z, so the
%     virtual particle never commands speeds the real robot
%     cannot achieve.
%   - Z is initialized at t=0 from the real EKF state X.
%
% Termination triggers (unchanged from v3):
%   - Algorithm returns done=true
%   - Algorithm's max_duration exceeded
%   - Safety violation
%   - Operator e-stop via /gt_lab/command
%   - User closes the figure window (CLI mode only)

    % --- 0. Parse arguments ---
    if nargin < 1 || isempty(algorithmName)
        cfg_tmp = gt_lab_yaml.load(fullfile(getenv('HOME'), ...
            'gt_lab_v5', 'config', 'experiment.yaml'));
        if isfield(cfg_tmp, 'algorithm')
            algorithmName = cfg_tmp.algorithm;
        else
            algorithmName = 'cooperative_consensus';
        end
    end
    algorithmName = char(algorithmName);

    p = inputParser;
    addParameter(p, 'record', true, @islogical);
    addParameter(p, 'plot', true, @islogical);
    parse(p, varargin{:});
    do_record = p.Results.record;
    do_plot = p.Results.plot;

    % --- 1. Read experiment config ---
    cfg_path = fullfile(getenv('HOME'), 'gt_lab_v5', 'config', ...
                        'experiment.yaml');
    cfg = gt_lab_yaml.load(cfg_path);

    robots_cfg = cfg.robots;
    robot_names = fieldnames(robots_cfg);
    N = numel(robot_names);
    ctrl_hz = cfg.control.ctrl_hz;
    W = cfg.arena.width;
    H = cfg.arena.height;
    auto_save = cfg.recording.auto_save;
    if isfield(cfg.recording, 'record_bag')
        do_record = do_record && cfg.recording.record_bag;
    end

    % v4 failsafe: saturation bound for U
    v_max = cfg.feedback_linearization.v_max;

    roles = cell(1, N);
    for i = 1:N
        r = robots_cfg.(robot_names{i});
        if isstruct(r)
            roles{i} = char(getfield_or(r, 'role', 'neutral'));
        else
            roles{i} = char(r);
        end
    end

    % --- 2. Load algorithm ---
    algo_yaml = fullfile(getenv('HOME'), 'gt_lab_v5', 'config', ...
                         'algorithms', [algorithmName '.yaml']);
    if ~isfile(algo_yaml); error('Algorithm YAML not found: %s', algo_yaml); end
    params = gt_lab_yaml.load(algo_yaml);
    if ~isfield(params, 'max_duration'); error('max_duration required in algorithm YAML'); end
    if ~exist(algorithmName, 'file'); error('Algorithm %s not on path', algorithmName); end
    algoFcn = str2func(algorithmName);

    % --- 3. ROS 2 setup ---
    node = ros2node(sprintf('/gt_lab_%s', algorithmName));
    store = RobotStateStore(N);
    colors = {'#E53935','#1E88E5','#43A047','#FB8C00', ...
              '#8E24AA','#00ACC1','#D81B60','#6D4C41'};

    subs = cell(1, N);
    ref_pubs = cell(1, N);
    for i = 1:N
        idx = i; ns = robot_names{i};
        subs{i} = ros2subscriber(node, ...
            sprintf('/%s/odometry/mixed', ns), ...
            'nav_msgs/Odometry', @(msg) store.update(idx, msg), ...
            'Reliability','reliable','Depth',10);
        ref_pubs{i} = ros2publisher(node, ...
            sprintf('/%s/reference', ns), ...
            'std_msgs/Float64MultiArray', ...
            'Reliability','reliable','Depth',1);
    end

    safety_ok = true;
    safety_reason = '';
    sub_safety = ros2subscriber(node, '/gt_lab/safety_status', ...
        'std_msgs/String', @safety_cb, ...
        'Reliability','reliable','Depth',10);

    operator_estop = false;
    sub_command = ros2subscriber(node, '/gt_lab/command', ...
        'std_msgs/String', @command_cb, ...
        'Reliability','reliable','Depth',10);

    pub_done = ros2publisher(node, '/gt_lab/experiment_done', ...
        'std_msgs/String', 'Reliability','reliable','Depth',1);

    % --- 4. Wait for all robots ---
    fprintf('Waiting for %d robots...\n', N);
    t0 = tic;
    while ~store.allReady() && toc(t0) < 30; pause(0.1); end
    if ~store.allReady(); error('Timeout: not all robots publishing'); end
    fprintf('All robots ready.\n');

    fprintf('(Reset handled externally -- GUI or scripts/reset_robots.sh)\n');

    % --- 5. Discovery pause ---
    fprintf('Publisher discovery pause (3s)...\n');
    pause(3);

    % --- 6. Create results folder ---
    results_dir = '';
    if auto_save
        ts = datestr(now, 'yyyymmdd_HHMMSS');
        results_dir = fullfile(getenv('HOME'), 'gt_lab_v5', 'results', ...
            sprintf('%s_%s', algorithmName, ts));
        mkdir(results_dir);
        copyfile(cfg_path, fullfile(results_dir, 'experiment.yaml'));
        copyfile(algo_yaml, fullfile(results_dir, 'algorithm_params.yaml'));
        algo_src = which(algorithmName);
        if ~isempty(algo_src)
            copyfile(algo_src, fullfile(results_dir, 'algorithm.m'));
        end
        fprintf('Results -> %s\n', results_dir);
    end

    % --- 7. Start bag recording ---
    if do_record && ~isempty(results_dir)
        bag_path = fullfile(results_dir, 'bag');
        bag_cmd = sprintf('ros2 bag record -o %s --regex "/(tb3_|gt_lab).*" &', bag_path);
        system(bag_cmd);
        fprintf('Bag recording started.\n');
    end

    % --- 8. Plot setup ---
    fig = [];
    if do_plot
        fig = figure('Name', sprintf('GT Lab v4 failsafe: %s (N=%d)', algorithmName, N), ...
            'NumberTitle', 'off', 'Position', [100 100 700 700]);
        ax = axes(fig); hold(ax, 'on'); grid(ax, 'on'); axis(ax, 'equal');
        xlim(ax, [-W/2-0.3, W/2+0.3]); ylim(ax, [-H/2-0.3, H/2+0.3]);
        xlabel(ax, 'X (m)'); ylabel(ax, 'Y (m)');
        title(ax, sprintf('%s [v4 failsafe backstepping] (N=%d)', algorithmName, N));
        rectangle(ax, 'Position', [-W/2, -H/2, W, H], ...
            'EdgeColor', [0.5 0.5 0.5], 'LineWidth', 2);

        trails = gobjects(1, N); markers = gobjects(1, N);
        history = cell(1, N);
        for i = 1:N
            c = sscanf(colors{min(i,numel(colors))}, '#%2x%2x%2x') / 255;
            history{i} = nan(2, 0);
            trails(i) = plot(ax, NaN, NaN, '-', 'Color', c, 'LineWidth', 1.5);
            markers(i) = plot(ax, NaN, NaN, 'o', 'Color', c, ...
                'MarkerFaceColor', c, 'MarkerSize', 10);
        end
        leg = cell(1, N);
        for i = 1:N; leg{i} = sprintf('%s (%s)', robot_names{i}, roles{i}); end
        legend(ax, markers, leg, 'Location', 'northeast');
    end

    pause(0.5);
    X0 = store.getAll();

    % --- 9. v4 failsafe: Initialize virtual particle Z from real X ---
    % Z = [zx; zy; zvx; zvy] per robot (4xN). Position from real state,
    % velocity starts at zero. This is Option X from the design talk.
    Z = zeros(4, N);
    Z(1:2, :) = X0(1:2, :);
    Z(3:4, :) = 0;
    U_prev = zeros(2, N);

    fprintf('v4 failsafe: virtual particles initialized at real positions\n');

    % --- 10. Control loop ---
    max_duration = params.max_duration;
    rate = ros2rate(node, ctrl_hz);
    dt = 1.0 / ctrl_hz;
    t_start = tic;
    iter = 0;
    termination_reason = 'unknown';

    fprintf('Running %s (max %.0fs) [v4 failsafe backstepping]...\n', ...
        algorithmName, max_duration);

    while true
        if do_plot && ~ishandle(fig)
            termination_reason = 'figure_closed';
            break;
        end

        iter = iter + 1;
        t = toc(t_start);

        if t > max_duration
            termination_reason = sprintf('timeout: %.0fs', max_duration);
            break;
        end

        if operator_estop
            termination_reason = 'operator_estop';
            fprintf('OPERATOR E-STOP\n');
            break;
        end

        % Read REAL robot state from EKF (for plotting, saving, init)
        X_real = store.getAll();

        % v4 failsafe: algorithm operates on Z (the virtual particle state),
        % NOT on X_real. Algorithm signature unchanged.
        X_for_algo = zeros(size(X_real));
        X_for_algo(1:2, :) = Z(1:2, :);
        for i = 1:N
            vd = norm(Z(3:4, i));
            if vd > 1e-3
                X_for_algo(3, i) = atan2(Z(4, i), Z(3, i));
            else
                X_for_algo(3, i) = X_real(3, i);
            end
        end
        X_for_algo(4:5, :) = Z(3:4, :);

        try
            [U, done_flag, reason] = algoFcn(X_for_algo, roles, params, t);
        catch ME
            fprintf('ALGORITHM ERROR: %s\n', ME.message);
            termination_reason = sprintf('error: %s', ME.message);
            break;
        end

        if ~safety_ok
            termination_reason = safety_reason;
            fprintf('SAFETY: %s\n', safety_reason);
            break;
        end

        % v4 failsafe: Saturate U so virtual particle stays within real
        % robot's capabilities.
        U_sat = U;
        for i = 1:N
            speed = norm(U_sat(:, i));
            if speed > v_max
                U_sat(:, i) = U_sat(:, i) * (v_max / speed);
            end
        end

        % v4 failsafe: Integrate virtual particle
        Z(1:2, :) = Z(1:2, :) + Z(3:4, :) * dt;
        Z(3:4, :) = U_sat;

        % Acceleration for feedforward (finite difference)
        A = (U_sat - U_prev) / dt;
        U_prev = U_sat;

        % Publish reference per robot: [zx, zy, zvx, zvy, ax, ay]
        for i = 1:N
            msg = ros2message(ref_pubs{i});
            msg.data = [Z(1, i); Z(2, i); Z(3, i); Z(4, i); ...
                        A(1, i); A(2, i)];
            send(ref_pubs{i}, msg);
        end

        % Plot uses REAL robot positions
        if do_plot && mod(iter, 5) == 0
            for i = 1:N
                history{i}(:, end+1) = X_real(1:2, i);
                set(trails(i), 'XData', history{i}(1,:), ...
                                'YData', history{i}(2,:));
                set(markers(i), 'XData', X_real(1,i), 'YData', X_real(2,i));
            end
            title(ax, sprintf('%s [v4 failsafe] (N=%d) t=%.1fs', ...
                algorithmName, N, t));
            drawnow limitrate;
        end

        if done_flag
            termination_reason = char(reason);
            break;
        end

        waitfor(rate);
    end

    duration = toc(t_start);

    % --- 11. Stop: publish zero-velocity reference ---
    for i = 1:N
        msg = ros2message(ref_pubs{i});
        msg.data = [Z(1, i); Z(2, i); 0; 0; 0; 0];
        send(ref_pubs{i}, msg);
    end

    if do_record
        system('pkill -INT -f "ros2 bag record"');
        pause(2);
    end

    fprintf('Terminated: %s (%.1fs)\n', termination_reason, duration);

    try
        m = ros2message(pub_done);
        m.data = sprintf('%s|%s|%.1fs', algorithmName, termination_reason, duration);
        send(pub_done, m);
        pause(0.2);
    catch; end

    % --- 12. Save results ---
    Xf = store.getAll();
    if auto_save && ~isempty(results_dir)
        if do_plot
            try
                savefig(fig, fullfile(results_dir, 'trajectories.fig'));
                exportgraphics(fig, fullfile(results_dir, 'trajectories.png'), ...
                    'Resolution', 300);
            catch; end
        end

        fid = fopen(fullfile(results_dir, 'summary.txt'), 'w');
        fprintf(fid, 'Experiment: %s [v4 failsafe backstepping]\n', algorithmName);
        fprintf(fid, 'Date: %s\n', datestr(now));
        fprintf(fid, 'Duration: %.1f s\n', duration);
        fprintf(fid, 'N_ROBOTS: %d\n', N);
        fprintf(fid, 'Termination: %s\n', termination_reason);
        fprintf(fid, 'Arena: %.1f x %.1f m\n', W, H);
        fprintf(fid, 'Architecture: backstepping reference tracking\n');
        for i = 1:N
            fprintf(fid, '  %s: role=%s start=(%.3f,%.3f) end=(%.3f,%.3f)\n', ...
                robot_names{i}, roles{i}, ...
                X0(1,i), X0(2,i), Xf(1,i), Xf(2,i));
        end
        fclose(fid);
        fprintf('Results saved: %s\n', results_dir);
    end

    if do_plot
        fprintf('Done. Close figure when finished.\n');
    else
        fprintf('Done.\n');
    end

    % --- Nested callbacks ---
    function safety_cb(msg)
        try
            s = jsondecode(char(msg.data));
            flds = fieldnames(s);
            for k = 1:numel(flds)
                f = flds{k};
                if startsWith(f, 'tb3_') && ~strcmp(s.(f), 'ok')
                    safety_ok = false;
                    safety_reason = sprintf('safety: %s on %s', s.(f), f);
                    return;
                end
            end
            safety_ok = true; safety_reason = '';
        catch; end
    end

    function command_cb(msg)
        try
            txt = char(msg.data);
            if contains(txt, 'emergency_stop') || contains(txt, 'estop')
                operator_estop = true;
            end
        catch; end
    end
end


function v = getfield_or(s, fld, dflt)
    if isfield(s, fld); v = s.(fld); else; v = dflt; end
end
