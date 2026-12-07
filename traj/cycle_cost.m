function [cost, info] = cycle_cost(cfg, x)
%CYCLE_COST 整周期成本函数：总时间 + 违约惩罚
%   [cost, info] = cycle_cost(cfg, x)
%   x: 6×1 平面分段时间 [去程1 去程2 去程3 回程1 回程2 回程3]（s）
%
%   整周期（串行，Z 与平面不同时运动，见申报书 3.1 简化）：
%     grasp → Z升(150) → 去程A→M→N→B → Z降(100)
%     → place → Z升(100) → 回程B→N→M→A → Z降(150)
%   Z 段用五次多项式解析最短时间（traj_z），平面段 4-3-4 由
%   PSO/PPSO 优化分段时间。
%
%   可行性：关节速度/加速度限位、关节角限位、静态碰撞
%   （晶圆盒包络）。违约量加权计入成本，为优化器提供梯度。

if nargin < 1
    cfg = config();
end

dt = 0.01;   % 成本评估采样周期（绘图用 info 可另行加密）

% --- 路径点逆解（解析，微秒级） ---
q_pts = ik_planar(cfg, cfg.path.points);
if any(q_pts.ok == false)
    cost = inf;
    info = struct('feasible', false, 'reason', '路径点不可达');
    return
end
QP = q_pts.q;

% --- 平面轨迹：去程 + 回程 ---
out = traj_434(QP,        x(1:3), dt);
ret = traj_434(flipud(QP), x(4:6), dt);

% --- Z 轴四段解析最短时间 ---
dz = [cfg.geom.z_trans - cfg.geom.z_pick,    % 1 取片后升
      cfg.geom.z_trans - cfg.geom.z_place,   % 2 工位2降
      cfg.geom.z_trans - cfg.geom.z_place,   % 3 放片后升
      cfg.geom.z_trans - cfg.geom.z_pick];   % 4 回到就位（降）
t_z = max(sqrt(5.7735 * dz / cfg.limits.zdd_max), ...
          1.875   * dz / cfg.limits.zd_max);

% --- 周期时间 ---
T = cfg.cycle.t_grasp + t_z(1) + sum(x(1:3)) + t_z(2) ...
  + cfg.cycle.t_place + t_z(3) + sum(x(4:6)) + t_z(4);

% --- 约束校验 ---
q   = [out.q;   ret.q];
qd  = [out.qd;  ret.qd];
qdd = [out.qdd; ret.qdd];

% 速度/加速度违约（超出量之和）
v_viol = sum(max(abs(qd)  - cfg.limits.qd_max,  0), 'all');
a_viol = sum(max(abs(qdd) - cfg.limits.qdd_max, 0), 'all');

% 关节角限位违约
l_viol = 0;
for j = 1:3
    l_viol = l_viol + sum(max(0, cfg.limits.qlim(j,1) - q(:,j))) ...
                    + sum(max(0, q(:,j) - cfg.limits.qlim(j,2)));
end

% 碰撞校验（去程、回程末端轨迹）
xy_out = fk_planar(cfg, out.q);
xy_ret = fk_planar(cfg, ret.q);
[c_hit, c_out] = collision_check(cfg, xy_out, [cfg.path.A; cfg.path.B]);
[r_hit, c_ret] = collision_check(cfg, xy_ret, [cfg.path.B; cfg.path.A]);
c_viol = sum(max(0, cfg.obstacles.clearance - [c_out, c_ret]));

% --- 成本 ---
cost = T ...
     + 50   * v_viol ...
     + 500  * a_viol ...
     + 500  * l_viol ...
     + 1000 * c_viol ...
     + 1e4  * double(c_hit | r_hit);

feasible = ~c_hit && ~r_hit && v_viol == 0 && a_viol == 0 && l_viol == 0;

info = struct('feasible', feasible, 'T', T, ...
    't_planar_out', x(1:3), 't_planar_ret', x(4:6), 't_z', t_z, ...
    'out', out, 'ret', ret, 'xy_out', xy_out, 'xy_ret', xy_ret, ...
    'q_pts', QP, 'viol', [v_viol, a_viol, l_viol, c_viol]);
end
