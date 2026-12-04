%% Export MATLAB Crane Simulation Results to Unity
% Run crane_v2.m first so t, x_aug, u, etc. exist.
% Then run this script. It updates Assets/Resources/crane_data.csv.

if ~exist('t', 'var') || ~exist('t_lqr', 'var') || ...
   ~exist('u', 'var') || ~exist('u_lqr', 'var') || ...
   ~exist('x_aug', 'var') || ~exist('x_aug_lqr', 'var')
    error('Run crane_v2.m before ExportToUnity.m.');
end

% V2 uses 23 PP states and 20 standard LQR states.
if size(x_aug,2) ~= 23 || size(x_aug_lqr,2) ~= 20
    error('Expected crane_v2.m results. Run crane_v2.m again before exporting.');
end

%% 1. Time Samples
t_common = (0:0.01:15)';

%% 2. Pole Placement Data
% Positions and cable length in m, swing angles in rad, forces in N.
pp_values = [x_aug(:,[1,5,9,3,7]), u];
pp_export = interp1(t, pp_values, t_common, 'linear');

%% 3. LQR Data
lqr_values = [x_aug_lqr(:,[1,5,9,3,7]), u_lqr];
lqr_export = interp1(t_lqr, lqr_values, t_common, 'linear');

%% 4. Write Unity CSV
all_values = [t_common, pp_export, lqr_export];

column_names = {'time', ...
    'px_pp', 'py_pp', 'L_pp', 'thx_pp', 'thy_pp', 'ux_pp', 'uy_pp', 'uL_pp', ...
    'px_lqr', 'py_lqr', 'L_lqr', 'thx_lqr', 'thy_lqr', 'ux_lqr', 'uy_lqr', 'uL_lqr'};

if size(all_values,2) ~= numel(column_names) || ...
   any(~isfinite(all_values(:)))
    error('Unity export contains invalid data. Check the simulation time and states.');
end

T = array2table(all_values, 'VariableNames', column_names);

unity_root = fileparts(mfilename('fullpath'));
assets_folder = fullfile(unity_root, 'Assets');
if ~exist(assets_folder, 'dir')
    error('Place ExportToUnity.m in the Unity project root (next to Assets).');
end

resources_folder = fullfile(assets_folder, 'Resources');
if ~exist(resources_folder, 'dir')
    mkdir(resources_folder);
end

csv_file = fullfile(resources_folder, 'crane_data.csv');
writetable(T, csv_file);

fprintf('Unity CSV updated: %s\n', csv_file);
fprintf('Rows: %d   Columns: %d\n', size(all_values,1), size(all_values,2));
