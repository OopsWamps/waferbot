%MAIN_DEMO 第 1 周交付演示：固定时间基线的整周期仿真
%   cd <仓库根目录> 后运行 main_demo
%   输出：周期分解、约束校验、results/ 下三张图

close all;
cfg = config();

% 基线分段时间（未优化）
x0 = cfg.exp.baseline_times;
[cost, info] = cycle_cost(cfg, x0);

fprintf('=== 整周期基线（未优化）===\n');
fprintf('总周期 T = %.3f s (cost=%.2f, feasible=%d)\n', info.T, cost, info.feasible);
fprintf('Z 段: %.3f / %.3f / %.3f / %.3f s\n', info.t_z);
fprintf('去程: %.2f + %.2f + %.2f s, 回程: %.2f + %.2f + %.2f s\n', ...
    [info.t_planar_out, info.t_planar_ret]);
fprintf('违约量 [vel acc qlim coll] = [%g %g %g %g]\n', info.viol);
fprintf('取放固定耗时: %.1f + %.1f s\n', cfg.cycle.t_grasp, cfg.cycle.t_place);

if ~exist('results', 'dir'), mkdir('results'); end

% --- 图1：平面轨迹与障碍包络 ---
f1 = figure('Name', '平面轨迹', 'Position', [100 100 800 600]);
hold on;
th = linspace(0, 2*pi, 100);
for k = 1:numel(cfg.obstacles.radius)
    c = cfg.obstacles.center(k,:);
    plot(c(1) + cfg.obstacles.radius(k)*cos(th), ...
         c(2) + cfg.obstacles.radius(k)*sin(th), 'k-', 'LineWidth', 1.2);
    plot(c(1) + (cfg.obstacles.radius(k)+cfg.obstacles.clearance)*cos(th), ...
         c(2) + (cfg.obstacles.radius(k)+cfg.obstacles.clearance)*sin(th), 'k--');
end
plot(info.xy_out(:,1), info.xy_out(:,2), 'b-', 'LineWidth', 1.5);
plot(info.xy_ret(:,1), info.xy_ret(:,2), 'm--', 'LineWidth', 1.5);
pts = cfg.path.points;
plot(pts(:,1), pts(:,2), 'ro', 'MarkerSize', 8, 'MarkerFaceColor', 'r');
labels = {'A(工位1)', 'M', 'N', 'B(工位2)'};
for i = 1:4
    text(pts(i,1)+12, pts(i,2)+12, labels{i});
end
plot(0, 0, 'kp', 'MarkerSize', 14, 'MarkerFaceColor', 'y');
axis equal; grid on;
xlabel('X (mm)'); ylabel('Y (mm)');
title('末端平面轨迹：去程（蓝实线）回程（品红虚线）与晶圆盒包络');
legend('', '', '', '去程', '回程', '路径点', '基座', 'Location', 'southoutside');
print(f1, 'results/fig1_planar_path.png', '-dpng');

% --- 图2：关节位置/速度/加速度 ---
f2 = figure('Name', '关节参数', 'Position', [120 120 900 700]);
t_out = info.out.t;
t_ret = info.ret.t + t_out(end) + info.t_z(2) + cfg.cycle.t_place + info.t_z(3);
subplot(3,1,1);
plot(t_out, info.out.q*180/pi, 'LineWidth', 1.2); hold on;
plot(t_ret, info.ret.q*180/pi, '--', 'LineWidth', 1.2);
ylabel('角度 (°)'); title('关节位置（实线=去程 虚线=回程）'); grid on;
legend('J1','J2','J3');
subplot(3,1,2);
plot(t_out, info.out.qd*180/pi, 'LineWidth', 1.2); hold on;
plot(t_ret, info.ret.qd*180/pi, '--', 'LineWidth', 1.2);
yline(cfg.limits.qd_max'*180/pi, 'r:');
ylabel('速度 (°/s)'); title('关节速度与限位'); grid on;
subplot(3,1,3);
plot(t_out, info.out.qdd, 'LineWidth', 1.2); hold on;
plot(t_ret, info.ret.qdd, '--', 'LineWidth', 1.2);
yline(cfg.limits.qdd_max(1), 'r:'); yline(-cfg.limits.qdd_max(1), 'r:');
ylabel('加速度 (rad/s²)'); xlabel('时间 (s)'); title('关节加速度与限位'); grid on;
print(f2, 'results/fig2_joint_profiles.png', '-dpng');

% --- 图3：Z 轴四段 ---
f3 = figure('Name', 'Z轴', 'Position', [140 140 700 500]);
hold on;
dz_seq = [cfg.geom.z_trans - cfg.geom.z_pick, cfg.geom.z_trans - cfg.geom.z_place, ...
          cfg.geom.z_trans - cfg.geom.z_place, cfg.geom.z_trans - cfg.geom.z_pick];
dir_seq = [+1, -1, +1, -1];   % 升为+1 降为-1
z0 = cfg.geom.z_pick;          % 周期起点：叶片在取片高度
t_acc = 0;
for k = 1:4
    [~, zp] = traj_z(cfg, dz_seq(k), 0.002);
    zprof = z0 + dir_seq(k) * zp.z;
    plot(t_acc + zp.t, zprof, 'LineWidth', 1.5);
    z0 = zprof(end);
    t_acc = t_acc + zp.t(end) + 0.15;   % 0.15s 间隔代表取放/等待
end
yline(cfg.geom.z_pick, 'k:'); yline(cfg.geom.z_trans, 'k:'); yline(cfg.geom.z_place, 'k:');
xlabel('时间 (s)'); ylabel('Z 高度 (mm)');
title('Z 轴四段五次多项式（取→升→放→回位）'); grid on;
print(f3, 'results/fig3_z_profile.png', '-dpng');

fprintf('图已保存至 results/\n');
