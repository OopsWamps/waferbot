%% 晶圆搬运机器人轨迹优化程序
% 作者：东华大学 李想

%% 主程序部分
clear; clc;

% 1. 机器人建模
L1 = 250; L2 = 250; L3 = 240; % 单位：mm
robot = SerialLink([
    Revolute('d', 0,    'a', 0,    'alpha', 0, 'modified', 'qlim', [-pi pi]);       % 关节1
    Revolute('d', 50,   'a', L1,   'alpha', 0, 'modified', 'qlim', [-pi/2 pi/2]);   % 关节2
    Revolute('d', 50,   'a', L2,   'alpha', 0, 'modified', 'qlim', [-2*pi/3 2*pi/3]);% 关节3
    Prismatic('theta',0,'a', L3,   'alpha', 0, 'modified', 'qlim', [0 400])        % 关节4
], 'name', 'WaferBot');

% 2. 轨迹规划参数
path_points = [
    0.4572  5.15e-6 -1.9742  % 起始点A
    1.1582 -1.1143  -1.6147  % 路径点M 
    0.8435 -2.3791  -0.0351  % 路径点N
    0.2296 -1.7742  -0.0262  % 终点B
];

% 3. 主程序流程
% 生成原始轨迹
t_segments = [1, 2, 1];
[q_orig, t_orig] = generate_353_traj(robot, path_points, t_segments);

% 粒子群优化
options = optimoptions('particleswarm',...
    'SwarmSize', 30,...
    'MaxIterations', 100,...
    'Display', 'iter');
opt_time = particleswarm(@(t)traj_cost(robot,path_points,t),3,...
    [0.5 0.5 0.5], [3 3 3], options);

% 生成优化轨迹
[q_opt, t_opt] = generate_353_traj(robot, path_points, opt_time);

% 4. 可视化
figure('Name','三维轨迹对比')
robot.plot(q_orig, 'trail','r-', 'workspace', [-1 1 -1 1 0 1]*500)
hold on
robot.plot(q_opt, 'trail','b-')
plot3(path_points(:,1), path_points(:,2), path_points(:,3),...
    'go', 'MarkerSize',8, 'LineWidth',2)

figure('Name','关节参数对比')
plot_joint_params(t_orig, q_orig, t_opt, q_opt)

%% 函数定义
function [q_traj, tvec] = generate_353_traj(robot, path_points, t_segments)
    validateattributes(t_segments, {'numeric'}, {'numel',3, 'positive'});
    
    t_total = sum(t_segments);
    sample_rate = 100;
    tvec = linspace(0, t_total, round(t_total*sample_rate))';
    q_traj = zeros(length(tvec), robot.n);
    
    t_breaks = [0, cumsum(t_segments)];
    
    for seg = 1:3
        idx = find(tvec >= t_breaks(seg) & tvec <= t_breaks(seg+1));
        current_t = tvec(idx) - t_breaks(seg);
        
        T_start = transl(path_points(seg,:));
        T_end = transl(path_points(seg+1,:));
        q_start = robot.ikine(T_start, 'mask',[1 1 1 0 0 0], 'tol',1e-3, 'pinv');
        q_end = robot.ikine(T_end, 'mask',[1 1 1 0 0 0], 'tol',1e-3, 'pinv');
        
        s = current_t / t_segments(seg);
        coeff = [2, -3, 0, 1];
        
        for j = 1:robot.n
            delta_q = q_end(j) - q_start(j);
            q_traj(idx,j) = q_start(j) + delta_q * polyval(coeff, s);
        end
    end
    
    q_traj = max(min(q_traj, robot.qlim(:,2)'), robot.qlim(:,1)');
end

function cost = traj_cost(robot, path_points, t)
    [q_traj, tvec] = generate_353_traj(robot, path_points, t);
    
    dt = mean(diff(tvec));
    vel = gradient(q_traj')' / dt;
    acc = gradient(vel')' / dt;
    
    vel_limits = 0.8 * robot.qlim(:,2)';
    vel_viol = sum(abs(vel(:,1:3)) > vel_limits(1:3), 'all');
    
    acc_limits = 1000;
    acc_viol = sum(abs(acc(:,1:3)) > acc_limits, 'all');
    
    cost = sum(t) + 10*vel_viol + 50*acc_viol;
end

function plot_joint_params(t1, q1, t2, q2)
    % 实现内容与之前相同
    figure('Name','关节参数对比')
    
    subplot(3,1,1)
    plot(t1, q1(:,1:3)*180/pi, 'LineWidth',1.5)
    hold on
    plot(t2, q2(:,1:3)*180/pi, '--', 'LineWidth',1.5)
    title('关节角度对比')
    ylabel('度 (°)')
    legend('关节1-原始','关节2-原始','关节3-原始','关节1-优化','关节2-优化','关节3-优化')
    
    subplot(3,1,2)
    v1 = gradient(q1')'./gradient(t1);
    v2 = gradient(q2')'./gradient(t2);
    plot(t1, v1(:,1:3)*180/pi, t2, v2(:,1:3)*180/pi, '--')
    title('关节速度对比')
    ylabel('度/秒 (°/s)')
    
    subplot(3,1,3)
    a1 = gradient(v1')'./gradient(t1);
    a2 = gradient(v2')'./gradient(t2);
    plot(t1, a1(:,1:3), t2, a2(:,1:3), '--')
    title('关节加速度对比')
    xlabel('时间 (s)')
    ylabel('弧度/s² (rad/s²)')
end