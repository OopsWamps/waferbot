function [tf, zprof] = traj_z(cfg, dz, dt)
%TRAJ_Z Z 轴五次多项式 + 解析最短时间
%   [tf, zprof] = traj_z(cfg, dz, dt)
%   dz   : 高度差绝对值（mm），rest-to-rest
%   tf   : 满足加速度与速度约束的最短持续时间（s）
%   zprof: 结构体 t/z/zd/zdd（dt 采样）
%
%   五次多项式 s(τ)=10τ³-15τ⁴+6τ⁵，τ=t/tf：
%     峰值加速度 = 5.7735·dz/tf²   → tf ≥ sqrt(5.7735·dz/zdd_max)
%     峰值速度   = 1.875·dz/tf     → tf ≥ 1.875·dz/zd_max
%   解析最短时间不需要进优化器（Q4 决策：Z 轴不参与 PPSO）。

if nargin < 1
    cfg = config();
end
if nargin < 3
    dt = 0.002;
end

tf = max(sqrt(5.7735 * dz / cfg.limits.zdd_max), ...
         1.875   * dz / cfg.limits.zd_max);

t = (0:dt:tf)';
tau = t / tf;
zprof.t = t;
zprof.z = dz * (10*tau.^3 - 15*tau.^4 + 6*tau.^5);
zprof.zd = dz * (30*tau.^2 - 60*tau.^3 + 30*tau.^4) / tf;
zprof.zdd = dz * (60*tau - 180*tau.^2 + 120*tau.^3) / tf^2;
end
