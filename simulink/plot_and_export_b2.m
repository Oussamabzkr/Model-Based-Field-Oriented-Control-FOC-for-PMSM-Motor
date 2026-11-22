%% plot_and_export_b2.m — Compatible with MATLAB R2018
if ~exist('../evidence', 'dir'), mkdir('../evidence'); end
t = (0:size(simout,1)-1)' * Ts;

T = array2table([t, simout], 'VariableNames', ...
    {'time_s','w_ref','wm','iq_ref','iq','id','vd','vq','da','db','dc'});
writetable(T, 'c_closed_loop_trace.csv');

fig = figure('Color', 'w', 'Position', [100 100 950 650]);
subplot(3,1,1);
plot(t*1e3, T.w_ref, 'k--', 'LineWidth', 1.4); hold on;
plot(t*1e3, T.wm, 'b', 'LineWidth', 1.6);
ylabel('\omega_m [rad/s]'); grid on;
title('PMSM FOC Step Response (0 \rightarrow 150 rad/s @ 10 ms, T_L = 0.10 N\cdotm @ 80 ms)');
legend('\omega_{ref}', '\omega_m', 'Location', 'southeast');

subplot(3,1,2);
plot(t*1e3, T.iq_ref, 'r--', 'LineWidth', 1.3); hold on;
plot(t*1e3, T.iq, 'g', 'LineWidth', 1.5);
plot(t*1e3, T.id, 'm', 'LineWidth', 1.2);
ylabel('Current [A]'); grid on;
legend('i_{q,ref}', 'i_q', 'i_d', 'Location', 'northeast');

subplot(3,1,3);
plot(t*1e3, T.da, 'LineWidth', 1.1); hold on;
plot(t*1e3, T.db, 'LineWidth', 1.1);
plot(t*1e3, T.dc, 'LineWidth', 1.1);
ylabel('SVPWM Duty [-]'); xlabel('Time [ms]'); grid on;
legend('d_a', 'd_b', 'd_c', 'Location', 'northeast');

print(fig, '../evidence/b2_step_responses.png', '-dpng', '-r200');
fprintf('Saved c_closed_loop_trace.csv and ../evidence/b2_step_responses.png\n');