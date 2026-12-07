%% 晶圆搬运机器人轨迹优化仿真
%% 1. 机器人建模（SCARA构型）
clear; clc;
% DH参数表
L1 = 250;  % 大臂长度(mm)
L2 = 250;  % 小臂长度(mm)
L3 = 240;  % 末端执行器长度(mm)

links = [
    Revolute('d', 0,    'a', 0,    'alpha', 0, 'modified', 'qlim', [-pi pi]);        % 关节1
    Revolute('d', 50,   'a', L1,   'alpha', 0, 'modified', 'qlim', [-pi/2 pi/2]);    % 关节2
    Revolute('d', 50,   'a', L2,   'alpha', 0, 'modified', 'qlim', [-2*pi/3 2*pi/3]);% 关节3
    Prismatic('theta',0,'a', L3,   'alpha', 0, 'modified', 'qlim', [0 400])          % 关节4（Z轴）
];

robot = SerialLink(links, 'name', 'Wafer Handler');
robot.teach(); 


%轨迹定义
path_points = [
    0    500   200       % 起始点A
    0    350   200       % 中间点M 
    303  175   200       % 中间点N
    500  250   200       % 终止点B
];

% 逆运动学求解
q_points = zeros(size(path_points,1), robot.n);
for i = 1:size(path_points,1)
    T = transl(path_points(i,1:3));
    q_points(i,:) = robot.ikine(T, 'mask', [1 1 1 0 0 0]); % 忽略旋转自由度
end

% 3. 轨迹生成与优化
% 生成初始轨迹
t_segments = [1, 2, 1]; 
[time_unopt, q_traj_unopt] = generateTrajectory(q_points, t_segments);

% 粒子群优化参数设置
try
    options = optimoptions('particleswarm',...
        'SwarmSize', 20,...
        'MaxIterations', 50,...
        'Display', 'iter');
catch
    options = optimoptions('particleswarm',...
        'SwarmSize', 20,...
        'MaxIter', 50,...
        'Display', 'iter');
end

% 执行优化
cost_func = @(t) trajectoryCost(robot, q_points, t);
[opt_times, min_cost] = particleswarm(cost_func, 3, [0.5 0.5 0.5], [3 3 3], options);

% 生成优化轨迹
[time_opt, q_traj_opt] = generateTrajectory(q_points, opt_times);

% 4. 可视化分析
figure('Position',[200 200 1200 900])

% 4.1 三维轨迹对比
subplot(2,2,[1,3]);
hold on;
plot3(path_points(:,1), path_points(:,2), path_points(:,3), 'ko-','LineWidth',2);
robot.plot(q_traj_opt, 'trail','r-','fps',30);   % 优化轨迹
robot.plot(q_traj_unopt, 'trail','b--','delay',0.1); % 原始轨迹
title('三维运动轨迹对比 \color{red}优化后 \color{blue}优化前');
xlabel('X(mm)'); ylabel('Y(mm)'); zlabel('Z(mm)');
view(45,30); grid on; axis equal;

% 4.2 关节角度对比
subplot(2,2,2);
hold on;
plot(time_opt, q_traj_opt(:,1:3), 'LineWidth',1.5);
stairs(cumsum([0 t_segments]), [q_points(:,1:3); q_points(end,1:3)], '--');
legend('关节1-优化','关节2-优化','关节3-优化','关节1-原始','关节2-原始','关节3-原始');
title('关节角度对比'); 
xlabel('时间(s)'); ylabel('角度(rad)');
grid on;

% 4.3 关节速度对比
subplot(2,2,4);
qd_opt = [zeros(1,3); diff(q_traj_opt)./diff(time_opt')];
qd_unopt = [zeros(1,3); diff(q_traj_unopt)./diff(time_unopt')];
plot(time_opt, qd_opt(:,1:3), 'LineWidth',1.5);
hold on;
plot(time_unopt, qd_unopt(:,1:3), '--');
title('关节速度对比'); 
xlabel('时间(s)'); ylabel('速度(rad/s)');
legend('关节1-优化','关节2-优化','关节3-优化','关节1-原始','关节2-原始','关节3-原始');
grid on;

%% 以下是函数定义部分（必须放在文件末尾）
%% 轨迹生成函数
function [t, q_traj] = generateTrajectory(q_points, t_segments)
    n_joints = size(q_points, 2);
    t = [];
    q_traj = [];
    
    for seg = 1:length(t_segments)
        t_seg = linspace(0, t_segments(seg), 50)';
        if seg > 1
            t_seg = t_seg + t(end);
        end
        
        q_seg = zeros(length(t_seg), n_joints);
        for j = 1:n_joints
            q_seg(:,j) = quinticpoly_single(...
                q_points(seg, j),...
                q_points(seg+1, j),...
                t_seg - t_seg(1)... % 确保从0开始
            );
        end
        
        t = [t; t_seg];
        q_traj = [q_traj; q_seg];
    end
end

%% 单关节五次多项式
function q = quinticpoly_single(q0, qf, t)
    if isempty(t)
        q = [];
        return;
    end
    
    tf = max(t);
    if tf == 0
        q = repmat(q0, length(t), 1);
        return;
    end

    % 构造约束矩阵
    A = [1   0    0       0        0         0;
         0   1    0       0        0         0;
         0   0    2       0        0         0;
         1   tf  tf^2    tf^3     tf^4      tf^5;
         0   1   2*tf    3*tf^2   4*tf^3    5*tf^4;
         0   0   2       6*tf    12*tf^2   20*tf^3];
    
    % 边界条件
    b = [q0; 0; 0; qf; 0; 0]; % 位置、速度、加速度约束
    
    % 求解系数
    coeff = A \ b;
    
    % 生成轨迹
    q = polyval(flip(coeff'), t);
end

%% 优化成本函数
function cost = trajectoryCost(robot, q_points, t)
    [time, q_traj] = generateTrajectory(q_points, t);
    
    % 时间成本
    time_cost = sum(t);
    
    % 速度约束
    qd = diff(q_traj)./diff(time);
    vel_violation = sum(sum(max(abs(qd(:,1:3)) - [2.5, 3.0, 2.0], 0)));
    
    % 加速度约束
    qdd = diff(qd)./diff(time(2:end));
    acc_violation = sum(sum(max(abs(qdd(:,1:3)) - [5.0, 6.0, 4.5], 0)));
    
    cost = time_cost + 10*vel_violation + 20*acc_violation;
end