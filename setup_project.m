% Run this once per MATLAB session, before opening any model.
% The models refer to the CAD parts by file name only, so the CAD folders
% have to be on the MATLAB path.
root = fileparts(mfilename('fullpath'));
addpath(fullfile(root, 'cad', 'step'), fullfile(root, 'cad', 'stl'), ...
        fullfile(root, 'simulation'), fullfile(root, 'analysis'));

% Third-party input files, not included in this repository
needed = {'robotParameters.m', 'torso.mat'};
for k = 1:numel(needed)
    if ~isfile(fullfile(root, 'simulation', needed{k}))
        error('Missing simulation/%s. See "Running the simulation" in README.md.', needed{k});
    end
end

% Dimensions, contact and controller parameters used by the models
run(fullfile(root, 'simulation', 'robotParameters.m'));

% Joint angle trajectories for the two legs (jAngsL, jAngsR)
load(fullfile(root, 'simulation', 'torso.mat'), 'jAngsL', 'jAngsR');
clear root needed k
