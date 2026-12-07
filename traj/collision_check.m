function [hit, min_clear] = collision_check(cfg, xy_path, endpoints)
%COLLISION_CHECK 平面轨迹静态碰撞校验（轨迹采样 vs 晶圆盒包络）
%   [hit, min_clear] = collision_check(cfg, xy_path, endpoints)
%   xy_path : m×2 末端平面轨迹采样
%   endpoints: 2×2 该轨迹的首末坐标（取放走廊入口）
%   hit     : true=碰撞
%   min_clear: 全程最小间隙（mm，负值表示侵入包络）
%
%   规则：晶圆盒/设备按圆形包络近似；末端沿径向走廊进出工位，
%   距任一端点 cfg.obstacles.corridor 范围内的采样点视为在
%   取放走廊内，不参与校验；其余采样点须与包络边界保持
%   cfg.obstacles.clearance 以上间隙。

n_obs = numel(cfg.obstacles.radius);
clearance = cfg.obstacles.clearance;
corridor = cfg.obstacles.corridor;

hit = false;
min_clear = inf;

for k = 1:n_obs
    c = cfg.obstacles.center(k,:);
    d = vecnorm(xy_path - c, 2, 2) - cfg.obstacles.radius(k);  % 到包络边界距离

    % 取放走廊豁免：靠近首端点或末端点 corridor 范围内的采样
    near_e1 = vecnorm(xy_path - endpoints(1,:), 2, 2) < corridor;
    near_e2 = vecnorm(xy_path - endpoints(2,:), 2, 2) < corridor;
    d_checked = d;
    d_checked(near_e1 | near_e2) = inf;

    min_clear = min(min_clear, min(d_checked));

    if any(d_checked < clearance)
        hit = true;
    end
end
end
