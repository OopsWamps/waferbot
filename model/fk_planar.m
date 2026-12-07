function xy = fk_planar(cfg, q)
%FK_PLANAR 平面 3R 正运动学（末端位置，mm）
%   xy = fk_planar(cfg, q)
%   q: n×3 关节角，xy: n×2 末端坐标
%   末端叶片沿 q1+q2+q3 方向伸出 L3

if nargin < 1
    cfg = config();
end

a12 = q(:,1) + q(:,2);
a123 = a12 + q(:,3);
xy = [cfg.geom.L1 * cos(q(:,1)) + cfg.geom.L2 * cos(a12) + cfg.geom.L3 * cos(a123), ...
      cfg.geom.L1 * sin(q(:,1)) + cfg.geom.L2 * sin(a12) + cfg.geom.L3 * sin(a123)];
end
