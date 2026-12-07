function cfg = config()
%CONFIG 全局参数集中定义（唯一事实来源）
%   单位约定：长度 mm，角度 rad，时间 s
%   所有参数在此处集中管理，其他文件不得硬编码

%% 1. 机器人几何（来源：program.m 原始设计，申报书一致）
cfg.geom.L1 = 250;          % 大臂长度 mm
cfg.geom.L2 = 250;          % 小臂长度 mm
cfg.geom.L3 = 240;          % 末端执行器（晶圆吸盘）长度 mm
cfg.geom.z_stroke = 400;    % Z 轴行程 mm

% Z 轴高度定义（末端吸盘工作高度）
cfg.geom.z_pick  = 50;      % 工位1取片高度 mm（晶圆盒内）
cfg.geom.z_place = 100;     % 工位2放片高度 mm
cfg.geom.z_trans = 200;     % 传输高度 mm（平面移动时）

%% 2. 关节限位
% 2.1 关节角范围（rad）
% 直驱晶圆机器人无公开的关节角度规格，此处为设计值：
% 取避让点可达所需的最小范围（大臂折叠角由叶片径向姿态决定，
% 最小可达末端半径 = L3 + sqrt(L1²+L2²+2·L1·L2·cos q2min)）
cfg.limits.qlim = [ ...
    -pi,       pi;        % 关节1 基座
    -160*pi/180, 160*pi/180;   % 关节2 大臂（直驱关节大折叠范围，参照 RND Θ330°/Roll360° 量级取设计值）
    -170*pi/180, 170*pi/180];  % 关节3 小臂
cfg.limits.zlim = [0, cfg.geom.z_stroke];

% 2.2 关节速度上限（rad/s）
% 来源：Robots and Design (RND Korea) SCARA Wafer Transfer Robot 官方规格
%   X 轴 360 deg/s = 6.283 rad/s（肩关节复合轴）
%   Roll 1,2 500 deg/s = 8.727 rad/s（末端翻转轴）
% 取整后作为本设计大臂/小臂/末端的速度限位
cfg.limits.qd_max = [6.28, 6.28, 8.73];

% 2.3 关节加速度上限（rad/s^2）
% 来源：文献假设值。直驱电机厂商规格表一般不公布关节加速度；
% 参考直驱 SCARA 实验平台的加速度量级（He et al., IEEE Access 2019）
% 与本项目 Z 轴指标的一致性取 30 rad/s^2，论文中标注为假设值
cfg.limits.qdd_max = [30, 30, 30];

% 2.4 Z 轴限位
% 速度来源：RND SCARA 规格 Z 轴 750 mm/s
% 加速度：申报书原指标"峰值 30 m/s^2"换算 30000 mm/s^2，保持一致
cfg.limits.zd_max  = 750;      % mm/s
cfg.limits.zdd_max = 30000;    % mm/s^2

%% 3. 平面路径点（径向极坐标定义：半径 mm，角度 deg）
% 晶圆为圆盘，末端叶片朝向以径向伸出为原则（真实晶圆机器人姿态）
% 4 点路径：A 工位1取片 → M 退出避让 → N 过渡 → B 工位2放片
% 半径受可达域约束：L3 + 折叠限位下的最小腕心半径 ≈ 327 mm 起
cfg.path.A = cart_from_polar(cfg, 650, 135);   % 工位1（晶圆盒）
cfg.path.M = cart_from_polar(cfg, 500,  75);   % 退出避让点
cfg.path.N = cart_from_polar(cfg, 500,  45);   % 过渡点
cfg.path.B = cart_from_polar(cfg, 650,  15);   % 工位2（工艺口）
cfg.path.points = [cfg.path.A; cfg.path.M; cfg.path.N; cfg.path.B];

%% 4. 障碍（晶圆盒/设备包络，2D 圆形，mm）
% 工位设备包络按圆形近似，中心位于各工位，末端进出沿径向走廊
cfg.obstacles.center = [cart_from_polar(cfg, 650, 135); ...
                        cart_from_polar(cfg, 650,  15)];
cfg.obstacles.radius = [120; 120];   % 包络半径 mm
cfg.obstacles.clearance = 30;        % 最小安全间隙 mm
% 走廊：接近工位端点前后该距离范围内不查碰撞（取放走廊）
% 须 ≥ 包络半径+安全间隙：末端从晶圆盒内退出要穿过间隙环
cfg.obstacles.corridor = cfg.obstacles.radius(1) + cfg.obstacles.clearance;  % 150 mm

%% 5. 取放固定耗时（s）
% 真空吸/放片与对准时间，按固定常数计入周期
cfg.cycle.t_grasp  = 0.3;
cfg.cycle.t_place  = 0.3;

%% 6. PSO / PPSO 参数（来源：申报书 PPSO 参数设置）
cfg.pso.swarm_size   = 30;
cfg.pso.max_iter     = 100;
cfg.pso.w_max        = 0.9;
cfg.pso.w_min        = 0.4;
cfg.pso.c1           = 2;
cfg.pso.c2           = 2;
cfg.pso.pioneer_frac = 1/3;      % 开拓者粒子占比
cfg.pso.shrink_every = 10;       % 每多少代执行一次空间收缩
cfg.pso.shrink_frac  = 0.8;      % 每次收缩后普通粒子空间变为原来的比例
% 申报书"速度约束±5 rad/s"为关节速度约束（在成本函数中处理），
% 粒子速度钳位按搜索空间比例设置：
cfg.pso.v_clamp_frac = 0.5;

%% 7. 实验设置
cfg.exp.n_runs      = 30;        % 独立重复次数
cfg.exp.baseline_times = [1.0 2.0 1.0 1.0 2.0 1.0];  % 固定时间基线：去程3段+回程3段
cfg.exp.t_min_frac  = 0.05;      % 每段时间下限（占工作空间尺度）s
cfg.exp.t_max       = 6.0;       % 每段时间上限 s
cfg.exp.seed        = 42;        % 随机种子（可复现）
end

%% 辅助：极坐标 → 直角坐标（deg）
function p = cart_from_polar(cfg, r, ang_deg)
p = r * [cosd(ang_deg), sind(ang_deg)];
end
