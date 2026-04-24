%START_SIMULINK_MCP_SESSION Initialize this MATLAB session for Codex Simulink MCP.
%
% Run this script once after opening MATLAB when Codex needs Simulink access.

projectRoot = '/Users/tft/Desktop/BİTİRME KAYNAK/gtm_design_MPC';
toolkitRoot = '/Users/tft/tools/simulink-agentic-toolkit';
toolboxPath = '/Users/tft/.local/share/MATLABMCPCoreServerToolkit.mltbx';

cd(projectRoot);

if exist('shareMATLABSession', 'file') ~= 2
    if exist(toolboxPath, 'file') == 2
        fprintf('Installing MATLAB MCP Core Server toolbox...\n');
        matlab.addons.install(toolboxPath);
    else
        warning('MCP toolbox file not found: %s', toolboxPath);
    end
end

addpath(toolkitRoot);
satk_initialize;

fprintf('\nSimulink MCP session initialized for Codex.\n');
fprintf('Project: %s\n', projectRoot);
