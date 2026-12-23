function make_gif(kinova_simulator)
%MAKE_GIF Draw the animation of the front page with the robot of the study.
%   make_gif('path/to/Kinova-Gen3-Geometric-Simulator')
%   It repeats one simulation of the study: path B, when the second motor
%   falls to half of its strength. The arm is drawn with the simulator in
%   https://github.com/johnnyzxc5/Kinova-Gen3-Geometric-Simulator
here = fileparts(mfilename('fullpath'));
addpath(fileparts(here));
run_reproduction('identity');                   % prepares the original code in .runtime

% The case "limited_authority" of simulation/frozen/benchmark_evidence/run_evidence.m
m = ftmpc.model();
c = ftmpc.config(); c.smooth_multiplier = .001;
o = ftv5.options(); o.max_time = 10;
duration = 3;
path = ftmpc.trajectory('Gravity', 'evaluation', m, c);
path = struct('profile', 'GravityReverse', 'q0', path.q1, 'q1', path.q0, 't', 0:c.Ts:duration, 'provenance', '');
[path.q, path.dq, path.ddq] = ftmpc.reference(path.t, path, duration);
[changes, measuring] = ftmpc.perturbation('nominal', 7053);
run = fte.simulate('Observer', path, duration, [.5 .8 .5], m, ftmpc.model(changes), c, o, measuring, 7053, zeros(12,1));
t = run.raw.tc;
torque = run.raw.true_health(2,:) .* run.raw.u(2,:);          % what the second motor gives
limit = run.raw.true_health(2,:) * m.taumax(2);               % the most that it can give
arrival = t(find(run.raw.phase(1,:) >= 1 - 1e-9, 1));
fprintf('The trip was planned for %.1f s and takes %.2f s\n', duration, arrival);

addpath(kinova_simulator); setup_kinova;
robot = kinova.model();
blue = [.145 .490 .878]; orange = [.957 .447 .188]; ink = [.2 .2 .2];
f = figure('Position', [80 80 960 420], 'Color', 'w', 'Visible', 'off');
if exist('theme', 'file'), theme(f, 'light'); end
left = axes(f, 'Position', [.02 .02 .46 .86]);
arm = kinova.draw_robot(run.raw.x(1:6,1), robot, left);
view(left, 40, 16); xlim(left, [-.6 .7]); ylim(left, [-.6 .7]); zlim(left, [0 1.15]);
text(left, 0, 0, .2848, 'second motor \rightarrow      ', 'HorizontalAlignment', 'right', 'FontSize', 12);
set(left, 'XTickLabel', [], 'YTickLabel', [], 'ZTickLabel', []); xlabel(left, ''); ylabel(left, ''); zlabel(left, '');
right = axes(f, 'Position', [.57 .15 .41 .68]); hold(right, 'on');
grid(right, 'on'); box(right, 'off'); xlim(right, [0 4]); ylim(right, [-45 45]);
top = plot(right, NaN, NaN, 'Color', ink, 'LineWidth', 1.5);
bottom = plot(right, NaN, NaN, 'Color', ink, 'LineWidth', 1.5);
gives = plot(right, NaN, NaN, 'Color', orange, 'LineWidth', 2.5);
xlabel(right, 'Time (s)'); ylabel(right, 'Torque of the second motor (N m)');
legend(right, [top gives], {'the most that it can give', 'what it gives'}, 'Location', 'southeast', 'Box', 'off');
set(right, 'FontSize', 11);
story = annotation(f, 'textbox', [.02 .89 .96 .10], 'EdgeColor', 'none', 'FontSize', 14, ...
    'FontWeight', 'bold', 'HorizontalAlignment', 'center', 'Color', ink);
file = fullfile(here, 'images', 'weak_motor.gif');
frames = [0:.07:arrival, arrival];
for k = 1:numel(frames)
    now = find(t <= frames(k) + 1e-9, 1, 'last');
    arm = kinova.draw_robot(run.raw.x(1:6,now), robot, left, arm);
    set(top, 'XData', t(1:now), 'YData', limit(1:now));
    set(bottom, 'XData', t(1:now), 'YData', -limit(1:now));
    set(gives, 'XData', t(1:now), 'YData', torque(1:now));
    if t(now) < .5, story.String = 'The robot starts a trip of 3 seconds';
    elseif t(now) < .8, story.String = 'The second motor loses half of its strength';
    elseif k < numel(frames), story.String = 'The controller makes a slower plan';
    else, story.String = sprintf('The robot arrives after %.1f seconds instead of %.0f', arrival, duration); end
    drawnow;
    [picture, colors] = rgb2ind(print(f, '-RGBImage', '-r96'), 48, 'nodither');
    if k == 1, imwrite(picture, colors, file, 'LoopCount', Inf, 'DelayTime', .8);
    else, imwrite(picture, colors, file, 'WriteMode', 'append', 'DelayTime', .07 + 2*(k == numel(frames))); end
end
close(f);
end
