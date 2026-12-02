function make_3d_trajectory_figure()
% Plot paired real PnP and temporal-filtered positions in camera coordinates.

scriptDir = fileparts(mfilename('fullpath'));
thesisDir = fileparts(scriptDir);
repoRoot = fileparts(fileparts(thesisDir));
dataPath = fullfile(repoRoot, 'experiments', 'final_20261202', 'data', ...
    'result', 'pose_6mark4_auto_temporal.csv');
figDir = fullfile(thesisDir, 'figs');

T = readtable(dataPath, 'TextType', 'string');
paired = T.raw_measurement_available == 1 & ...
    T.output_pose_available == 1 & T.output_source == "filtered_measurement";
T = T(paired, :);
assert(height(T) == 12895, 'Unexpected number of paired R0/R1 poses.');

timeUs = T.timestamp;
raw = [T.raw_x, T.raw_y, T.raw_z];
filtered = [T.output_x, T.output_y, T.output_z];
breakAfter = find(diff(timeUs) > 10000);
rawPlot = insertGaps(raw, breakAfter);
filteredPlot = insertGaps(filtered, breakAfter);

fig = figure('Color', 'white', 'Units', 'centimeters', ...
    'Position', [2, 2, 17.6, 10.0], 'Renderer', 'painters');
ax = axes(fig, 'FontName', 'Arial', 'FontSize', 8, ...
    'LineWidth', 0.65, 'Box', 'on', 'GridAlpha', 0.18, ...
    'Color', 'white', 'XColor', [0.2, 0.2, 0.2], ...
    'YColor', [0.2, 0.2, 0.2], 'ZColor', [0.2, 0.2, 0.2], ...
    'GridColor', [0.65, 0.68, 0.70]);
ax.Position = [0.11, 0.17, 0.77, 0.77];
hold(ax, 'on');
grid(ax, 'on');

r0 = plot3(ax, rawPlot(:,1), rawPlot(:,2), rawPlot(:,3), ...
    'Color', [0.70, 0.77, 0.82], 'LineWidth', 0.38);
r1 = plot3(ax, filteredPlot(:,1), filteredPlot(:,2), filteredPlot(:,3), ...
    'Color', [0.82, 0.30, 0.08], 'LineWidth', 1.15);

xlabel(ax, 'X (mm)');
ylabel(ax, 'Y (mm)');
zlabel(ax, 'Z (mm)');
axis(ax, 'equal');
axis(ax, 'tight');
view(ax, 35, 24);
camproj(ax, 'orthographic');
legend(ax, [r0, r1], {'R0 (before filter)', 'R1 (after filter)'}, ...
    'Location', 'best', 'Box', 'off', 'FontSize', 8, 'TextColor', [0.15, 0.15, 0.15]);

if ~exist(figDir, 'dir')
    mkdir(figDir);
end
exportgraphics(fig, fullfile(figDir, 'real_pose_3d_trajectory.pdf'), ...
    'ContentType', 'vector', 'BackgroundColor', 'white');
exportgraphics(fig, fullfile(figDir, 'real_pose_3d_trajectory.png'), ...
    'Resolution', 300, 'BackgroundColor', 'white');
close(fig);
fprintf('Paired samples: %d; duration: %.3f s; gaps > 10 ms: %d\n', ...
    height(T), (timeUs(end) - timeUs(1)) / 1e6, numel(breakAfter));
fprintf('R0 ranges (mm): X %.1f..%.1f, Y %.1f..%.1f, Z %.1f..%.1f\n', ...
    min(raw(:,1)), max(raw(:,1)), min(raw(:,2)), max(raw(:,2)), ...
    min(raw(:,3)), max(raw(:,3)));
end

function out = insertGaps(values, breakAfter)
out = nan(size(values, 1) + numel(breakAfter), 3);
sourceIndex = 1;
targetIndex = 1;
gapIndex = 1;
for k = 1:size(values, 1)
    out(targetIndex, :) = values(sourceIndex, :);
    sourceIndex = sourceIndex + 1;
    targetIndex = targetIndex + 1;
    if gapIndex <= numel(breakAfter) && breakAfter(gapIndex) == k
        targetIndex = targetIndex + 1;
        gapIndex = gapIndex + 1;
    end
end
end
