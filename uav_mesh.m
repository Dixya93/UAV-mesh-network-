clc; clear; close all;

% Simulation Setup
N = 10;          % number of UAVs
area = 1000;     % 1km x 1km area in meters
range = 400;     % WiFi-like transmission range in meters

% Place UAVs randomly
x = rand(N,1) * area;
y = rand(N,1) * area;
z = rand(N,1) * 50 + 50;   % altitude between 50m and 100m

% Place GCS at center ground level
gcs_x = 500;
gcs_y = 500;
gcs_z = 0;
% Visualize initial positions
figure;
scatter3(x, y, z, 100, 'b', 'filled');   % UAVs in blue
hold on;
scatter3(gcs_x, gcs_y, gcs_z, 200, 'r', '^', 'filled');  % GCS in red
grid on;
xlabel('X (meters)');
ylabel('Y (meters)');
zlabel('Altitude (meters)');
title('UAV Mesh Network — Initial Positions');
legend('UAVs', 'GCS');
% Mobility Parameters
T = 100;          % simulation time in seconds
dt = 1;           % timestep = 1 second
alpha = 0.75;     % memory factor (smoothness of movement)
mean_v = 10;      % mean UAV speed in m/s (realistic drone speed)
sigma_v = 2;      % randomness in speed

% Initialize velocities randomly
vx = randn(N,1) * sigma_v;
vy = randn(N,1) * sigma_v;
vz = randn(N,1) * sigma_v * 0.1;  % UAVs move mostly horizontally

% Store positions over time
x_hist = zeros(N, T);
y_hist = zeros(N, T);
z_hist = zeros(N, T);
x_hist(:,1) = x;
y_hist(:,1) = y;
z_hist(:,1) = z;
% Simulate movement
for t = 2:T
    % Gauss-Markov velocity update
    vx = alpha*vx + (1-alpha)*mean_v + sqrt(1-alpha^2)*randn(N,1)*sigma_v;
    vy = alpha*vy + (1-alpha)*mean_v + sqrt(1-alpha^2)*randn(N,1)*sigma_v;
    vz = alpha*vz + (1-alpha)*0      + sqrt(1-alpha^2)*randn(N,1)*sigma_v*0.1;

    % Update positions
    x(:) = x(:) + vx*dt;
    y(:) = y(:) + vy*dt;
    z(:) = z(:) + vz*dt;

    % Boundary conditions — keep UAVs inside the area
    x(:) = max(0, min(area, x(:)));
    y(:) = max(0, min(area, y(:)));
    z(:) = max(50, min(150, z(:)));

    % Store positions
    x_hist(:,t) = x;
    y_hist(:,t) = y;
    z_hist(:,t) = z;
end
% Check: print how far UAV 1 traveled
total_dist = sum(sqrt(diff(x_hist(1,:)).^2 + diff(y_hist(1,:)).^2));
fprintf('UAV 1 traveled %.1f meters in %d seconds\n', total_dist, T);
% Step 3 — Build connectivity graph at each timestep
adj_hist = zeros(N, N, T);   % adjacency matrix over time

for t = 1:T
    % Current positions at timestep t
    pos = [x_hist(:,t), y_hist(:,t), z_hist(:,t)];

    % Calculate all pairwise distances at once
    for i = 1:N
        for j = i+1:N
            d = sqrt((pos(i,1)-pos(j,1))^2 + ...
                (pos(i,2)-pos(j,2))^2 + ...
                (pos(i,3)-pos(j,3))^2);

            if d <= range
                adj_hist(i,j,t) = 1;
                adj_hist(j,i,t) = 1;
            end
        end
    end
end

% Check at timestep 1
fprintf('Connections at t=1: %d active links\n', sum(sum(adj_hist(:,:,1)))/2);
% Step 4 — Check GCS connectivity using BFS
% Add GCS as node N+1
gcs_node = N + 1;

% Store connectivity results over time
connected_hist = zeros(N, T);  % 1 if UAV i can reach GCS at time t

for t = 1:T
    % Get current adjacency matrix
    adj = adj_hist(:,:,t);

    % Calculate distance from each UAV to GCS
    gcs_pos = [gcs_x, gcs_y, gcs_z];

    for i = 1:N
        uav_pos = [x_hist(i,t), y_hist(i,t), z_hist(i,t)];
        d_to_gcs = sqrt(sum((uav_pos - gcs_pos).^2));

        % Direct link to GCS?
        if d_to_gcs <= range
            connected_hist(i,t) = 1;
            continue;  % no need for BFS, already connected
        end

        % BFS through mesh to find path to GCS
        visited = zeros(1, N);
        queue = i;          % start BFS from this UAV
        visited(i) = 1;
        found = 0;

        while ~isempty(queue) && ~found
            current = queue(1);
            queue = queue(2:end);  % pop front

            % Check all neighbors of current node
            for j = 1:N
                if adj(current,j) == 1 && ~visited(j)
                    visited(j) = 1;

                    % Can this neighbor reach GCS directly?
                    nb_pos = [x_hist(j,t), y_hist(j,t), z_hist(j,t)];
                    d = sqrt(sum((nb_pos - gcs_pos).^2));

                    if d <= range
                        found = 1;
                        break;
                    end
                    queue = [queue, j];  % add to queue
                end
            end
        end
        connected_hist(i,t) = found;
    end
end

% Summary
avg_connectivity = mean(mean(connected_hist)) * 100;
fprintf('Average connectivity to GCS: %.1f%%\n', avg_connectivity);
% Step 5 — Visualize network at t=1
figure;
hold on;

% Draw UAVs
for i = 1:N
    if connected_hist(i,1) == 1
        % Connected UAV — green
        scatter3(x_hist(i,1), y_hist(i,1), z_hist(i,1), 150, 'g', 'filled');
    else
        % Isolated UAV — red
        scatter3(x_hist(i,1), y_hist(i,1), z_hist(i,1), 150, 'r', 'filled');
    end
end

% Draw GCS
scatter3(gcs_x, gcs_y, gcs_z, 300, 'k', '^', 'filled');

% Draw active links between UAVs
for i = 1:N
    for j = i+1:N
        if adj_hist(i,j,1) == 1
            plot3([x_hist(i,1), x_hist(j,1)], ...
                [y_hist(i,1), y_hist(j,1)], ...
                [z_hist(i,1), z_hist(j,1)], ...
                'b-', 'LineWidth', 1.5);
        end
    end
end

% Draw links from UAVs to GCS
for i = 1:N
    uav_pos = [x_hist(i,1), y_hist(i,1), z_hist(i,1)];
    d = sqrt(sum((uav_pos - [gcs_x, gcs_y, gcs_z]).^2));
    if d <= range
        plot3([x_hist(i,1), gcs_x], ...
            [y_hist(i,1), gcs_y], ...
            [z_hist(i,1), gcs_z], ...
            'g--', 'LineWidth', 2);
    end
end

grid on;
xlabel('X (meters)');
ylabel('Y (meters)');
zlabel('Altitude (meters)');
title('UAV Mesh Network — t=1 (Green=Connected, Red=Isolated)');
legend('Connected UAV', 'Isolated UAV', 'GCS', 'UAV-UAV link', 'UAV-GCS link');
% Step 6 — Scaling Experiment
N_values = [5, 10, 20, 30, 50, 75, 100];
connectivity_results = zeros(1, length(N_values));

for n_idx = 1:length(N_values)
    N_test = N_values(n_idx);

    % Place UAVs randomly
    x_t = rand(N_test,1) * area;
    y_t = rand(N_test,1) * area;
    z_t = rand(N_test,1) * 50 + 50;

    % Initialize velocities
    vx_t = randn(N_test,1) * sigma_v;
    vy_t = randn(N_test,1) * sigma_v;
    vz_t = randn(N_test,1) * sigma_v * 0.1;

    % Store history
    x_h = zeros(N_test, T);
    y_h = zeros(N_test, T);
    z_h = zeros(N_test, T);
    x_h(:,1) = x_t;
    y_h(:,1) = y_t;
    z_h(:,1) = z_t;

    % Simulate movement
    for t = 2:T
        vx_t = alpha*vx_t + (1-alpha)*mean_v + sqrt(1-alpha^2)*randn(N_test,1)*sigma_v;
        vy_t = alpha*vy_t + (1-alpha)*mean_v + sqrt(1-alpha^2)*randn(N_test,1)*sigma_v;
        vz_t = alpha*vz_t + (1-alpha)*0      + sqrt(1-alpha^2)*randn(N_test,1)*sigma_v*0.1;

        x_t = max(0, min(area, x_t + vx_t*dt));
        y_t = max(0, min(area, y_t + vy_t*dt));
        z_t = max(50, min(150, z_t + vz_t*dt));

        x_h(:,t) = x_t;
        y_h(:,t) = y_t;
        z_h(:,t) = z_t;
    end

    % Calculate connectivity
    conn = zeros(N_test, T);
    gcs_pos = [gcs_x, gcs_y, gcs_z];

    for t = 1:T
        % Build adjacency matrix
        adj_t = zeros(N_test, N_test);
        pos_t = [x_h(:,t), y_h(:,t), z_h(:,t)];

        for i = 1:N_test
            for j = i+1:N_test
                d = sqrt(sum((pos_t(i,:) - pos_t(j,:)).^2));
                if d <= range
                    adj_t(i,j) = 1;
                    adj_t(j,i) = 1;
                end
            end
        end

        % BFS for each UAV
        for i = 1:N_test
            d_gcs = sqrt(sum(([x_h(i,t), y_h(i,t), z_h(i,t)] - gcs_pos).^2));
            if d_gcs <= range
                conn(i,t) = 1;
                continue;
            end

            visited = zeros(1, N_test);
            queue = i;
            visited(i) = 1;
            found = 0;

            while ~isempty(queue) && ~found
                current = queue(1);
                queue = queue(2:end);
                for j = 1:N_test
                    if adj_t(current,j)==1 && ~visited(j)
                        visited(j) = 1;
                        d = sqrt(sum(([x_h(j,t), y_h(j,t), z_h(j,t)] - gcs_pos).^2));
                        if d <= range
                            found = 1;
                            break;
                        end
                        queue = [queue, j];
                    end
                end
            end
            conn(i,t) = found;
        end
    end

    connectivity_results(n_idx) = mean(mean(conn)) * 100;
    fprintf('N=%d: %.1f%% connectivity\n', N_test, connectivity_results(n_idx));
end