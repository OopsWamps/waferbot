function res = ik_planar(cfg, xy)
%IK_PLANAR 平面 3R 解析逆解（叶片径向伸出姿态）
%   res = ik_planar(cfg, xy)
%   xy    : n×2 末端平面坐标（mm）
%   res.q : n×3 关节角（rad），叶片指向径向（q1+q2+q3 = atan2(y,x)）
%   res.ok: n×1 可达标志
%
%   晶圆为圆盘，叶片平面内朝向不受约束，按真实晶圆机器人
%   惯例取径向伸出姿态：末端位于 r·[cosφ, sinφ]，腕心位于
%   (r-L3)·[cosφ, sinφ]，将 3R 退化为标准 2R 肘部逆解。
%   肘部取 q2 ≤ 0 分支（折叠构型，与工作空间采样一致）。
%
%   不用数值 ikine：PSO 成本函数每代要解数百次逆解，
%   解析解毫秒级完成且无收敛性问题。

if nargin < 1
    cfg = config();
end

n = size(xy, 1);
q = zeros(n, 3);
ok = true(n, 1);

r = hypot(xy(:,1), xy(:,2));
phi = atan2(xy(:,2), xy(:,1));

% 腕心半径 = 末端半径 - 叶片长度
rw = r - cfg.geom.L3;

% 2R 逆解（腕心位于极径 rw，极角 phi）
% 肘角：cos q2 = (rw² - L1² - L2²)/(2·L1·L2)
c2 = (rw.^2 - cfg.geom.L1^2 - cfg.geom.L2^2) ./ (2 * cfg.geom.L1 * cfg.geom.L2);
ok(abs(c2) > 1 + 1e-9) = false;
c2 = min(max(c2, -1), 1);   % 数值边界钳位

% q2 ≤ 0 折叠分支
s2 = -sqrt(max(1 - c2.^2, 0));
q(:,2) = atan2(s2, c2);
q(:,1) = phi - atan2(cfg.geom.L2 .* s2, cfg.geom.L1 + cfg.geom.L2 .* c2);
q(:,3) = phi - q(:,1) - q(:,2);         % 末端保持径向

% 关节限位校验
for j = 1:3
    bad = q(:,j) < cfg.limits.qlim(j,1) | q(:,j) > cfg.limits.qlim(j,2);
    ok(bad) = false;
end

res = struct('q', q, 'ok', ok);
end
