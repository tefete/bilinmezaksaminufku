% d.e.cox@larc.nasa.gov
% $Id: setup.m 4852 2013-08-06 22:12:54Z cox $

% Add mat file directory
addpath(genpath('./config/'));

% Add mfiles directories.
addpath('./mfiles');

% Add compilex code directory
addpath('./obj');

% Add libriary directory
addpath('./libs');

rehash path


% Close model if open, prompt if changed.
if not(isempty(find_system('SearchDepth', 0, 'Name', 'gtm_design')))
    if strcmp(get_param('gtm_design', 'Dirty'), 'on')
      fprintf(1,'  gtm_design model has been changed, saving automatically...');
      clearmws % Suppreses warning mesage about model workspace
      save_system('gtm_design');
      fprintf(1,' Done.\n');
    end
    % terminate if left in paused state. matlab will not close paused model.
    if strcmp(get_param('gtm_design', 'SimulationStatus'), 'paused')
        gtm_design([], [], [], 'term');
    end
    bdclose('gtm_design');
end

% Clear simout* variables to ensure clean initialization
clear simout simout_names SimWSout

% Clear precompiled functions so edits in external mfiles are picked up.
clear functions %#ok<CLFUNC>

% Load MPC data and normalize the Multiple MPC Controllers block settings
% before the model is compiled by trimming/linearization utilities.
warning('off','Simulink:SL_MdlFileNotOnPath'); % Suppress spurious warnings
load_system('gtm_design');
mpc_loaded = false;
try
    [mpc_loaded, ~] = gtm_mpc_prepare_model('gtm_design', 'mpc_data.mat');
catch ME
    warning('gtm_mpc:setup:prepareFailed', '%s', ME.message);
end

if ~mpc_loaded
    try
        set_param('gtm_design/Input Generator/Subsystem1', 'Commented', 'on');
        fprintf(1, '  MPC verisi bulunamadi, Input Generator/Subsystem1 gecici olarak comment edildi.\n');
    catch ME
        warning('gtm_mpc:setup:commentFailed', '%s', ME.message);
    end
else
    try
        set_param('gtm_design/Input Generator/Subsystem1', 'Commented', 'off');
    catch ME
        warning('gtm_mpc:setup:activateFailed', '%s', ME.message);
    end
end

% Do not open the diagram during scripted setup. Automated simulations and
% tests should stay independent from GUI/dialog state.

% load nominal starting point
loadmws(init_design('GTM_T2'),'gtm_design');

% Trim model, and load trimmed conditions
appendmws(trimgtm(struct('eas',95, 'gamma',0)));

warning('on','Simulink:SL_MdlFileNotOnPath');
