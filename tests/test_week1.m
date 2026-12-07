%TEST_WEEK1 第 1 周模块验收测试（无界面，可 -batch 运行）
%   运行：cd <仓库根目录>; addpath(genpath(pwd)); tests/test_week1
%   全部通过输出 "ALL TESTS PASSED"，任一失败报错终止。

close all;
fail = @(msg) error('TEST FAILED: %s', msg);
cfg = config();

%% T1 逆解往返一致性（路径点 + 随机可达点）
rng(1);
th = rand(50,1)*2*pi;
% 可达域下限：q2min=-160° 折叠限位 → rw_min ≈ 87，r_min ≈ 327 mm
rw_min = sqrt(cfg.geom.L1^2 + cfg.geom.L2^2 + ...
              2*cfg.geom.L1*cfg.geom.L2*cosd(160));
r  = cfg.geom.L3 + rw_min + 10 + rand(50,1) * ...
     (cfg.geom.L1 + cfg.geom.L2 - 10 - rw_min);
xy_rand = [r .* cos(th), r .* sin(th)];
xy_test = [cfg.path.points; xy_rand];
q = ik_planar(cfg, xy_test);
xy_back = fk_planar(cfg, q.q);
err = max(vecnorm(xy_back - xy_test, 2, 2));
if err > 1e-6, fail(sprintf('IK 往返误差 %.3g mm', err)); end
if any(q.ok(1:4) == false), fail('路径点不可达'); end

%% T2 4-3-4 连续性与边界条件
t_seg = [1.2 1.5 1.0];
dt = 0.002;
tr = traj_434(q.q(1:4,:), t_seg, dt);
T = sum(t_seg);
% 边界：起止静止
if abs(tr.q(1,1) - q.q(1,1)) > 1e-6, fail('4-3-4 起点位置不符'); end
if max(abs(tr.qd(1,:))) > 1e-6, fail('4-3-4 起点速度非零'); end
if max(abs(tr.qdd(1,:))) > 1e-6, fail('4-3-4 起点加速度非零'); end
if abs(tr.q(end,1) - q.q(4,1)) > 1e-6, fail('4-3-4 终点位置不符'); end
if max(abs(tr.qd(end,:))) > 1e-6, fail(sprintf('4-3-4 终点速度非零: %g', max(abs(tr.qd(end,:))))); end
if max(abs(tr.qdd(end,:))) > 1e-6, fail('4-3-4 终点加速度非零'); end
% 中间点时刻 = t_seg(1) 与 t_seg(1)+t_seg(2) 处位置连续
[~, i1] = min(abs(tr.t - t_seg(1)));
[~, i2] = min(abs(tr.t - (t_seg(1)+t_seg(2))));
if abs(tr.q(i1,1) - q.q(2,1)) > 1e-6, fail('4-3-4 M 点位置不符'); end
if abs(tr.q(i2,1) - q.q(3,1)) > 1e-6, fail('4-3-4 N 点位置不符'); end
% 数值验证导数与解析导数一致（中心差分）
h = 1e-5;
[~, im] = max(abs(tr.qd(:,1)));
tm = tr.t(im);
if tm > h && tm < T - h
    dq_num = (interp1(tr.t, tr.q(:,1), tm+h) - interp1(tr.t, tr.q(:,1), tm-h)) / (2*h);
    if abs(dq_num - tr.qd(im,1)) > 1e-4 * max(1, abs(tr.qd(im,1))), fail('4-3-4 解析速度与数值微分不符'); end
end

%% T3 Z 轴五次多项式最短时间
[tf, zp] = traj_z(cfg, 150, 0.001);
pk_acc = max(abs(zp.zdd));
pk_vel = max(abs(zp.zd));
acc_theory = 5.7735 * 150 / tf^2;
if abs(pk_acc - acc_theory) > 1e-2 * acc_theory, fail('Z 峰值加速度与解析式不符'); end
if pk_vel > cfg.limits.zd_max * 1.001, fail('Z 峰值速度超限'); end
if abs(zp.z(end) - 150) > 1e-6, fail('Z 终点位置不符'); end
if abs(zp.zd(end)) > 1e-6 || abs(zp.zd(1)) > 1e-6, fail('Z 起止速度非零'); end

%% T4 整周期成本函数（固定时间基线）
x0 = cfg.exp.baseline_times;
[cost, info] = cycle_cost(cfg, x0);
if ~isfinite(cost), fail('基线成本无穷大'); end
fprintf('基线整周期: T=%.3f s, feasible=%d, T_breakdown: Z=[%.3f %.3f %.3f %.3f] s\n', ...
    info.T, info.feasible, info.t_z);
fprintf('  违约量 [vel acc qlim coll] = [%g %g %g %g]\n', info.viol);
% 缩短时间应推高成本（惩罚生效）
[cost2, info2] = cycle_cost(cfg, x0 * 0.3);
if cost2 <= cost, fail('时间压缩后成本未上升，惩罚可能失效'); end
fprintf('压缩0.3x: T=%.3f feasible=%d cost=%.2f (baseline cost=%.2f)\n', ...
    info2.T, info2.feasible, cost2, cost);

%% T5 工作空间包络检查
r_pts = vecnorm(cfg.path.points, 2, 2);
if any(r_pts < cfg.geom.L3 + rw_min) || any(r_pts > cfg.geom.L1 + cfg.geom.L2 + cfg.geom.L3)
    fail('路径点超出可达环形空间');
end

fprintf('ALL TESTS PASSED\n');
