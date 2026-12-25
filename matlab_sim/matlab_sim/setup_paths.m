function root_dir = setup_paths()
%SETUP_PATHS Adds core/, models/, scripts/, and demo_steps/ to MATLAB path.
root_dir = fileparts(mfilename('fullpath'));
addpath(root_dir);
addpath(fullfile(root_dir, 'core'));
addpath(fullfile(root_dir, 'models'));
addpath(fullfile(root_dir, 'scripts'));
addpath(fullfile(root_dir, 'demo_steps'));
end
