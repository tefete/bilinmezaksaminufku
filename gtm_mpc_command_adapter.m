function cmd = gtm_mpc_command_adapter(TD, idx, base_idx, mv_lon, mv_lat)
%GTM_MPC_COMMAND_ADAPTER Convert MPC delta moves to plant command offsets.
%
% The GTM_T2 plant adds MWS.bias.* internally. If the model workspace is
% loaded at TD(base_idx), Input Generator must therefore output command
% offsets relative to that base trim:
%
%   plant_actual_command = TD(base_idx).trim + this_output
%
% Multiple MPC blocks produce moves relative to the active scheduled trim
% TD(idx). This adapter adds the trim-difference term:
%
%   this_output = mv_delta + TD(idx).trim - TD(base_idx).trim

if nargin < 4 || isempty(mv_lon)
    mv_lon = [0; 0];
end
if nargin < 5 || isempty(mv_lat)
    mv_lat = [0; 0];
end

idx = local_check_idx(TD, idx);
base_idx = local_check_idx(TD, base_idx);
mv_lon = mv_lon(:);
mv_lat = mv_lat(:);

if numel(mv_lon) ~= 2
    error('mv_lon must be [elevator_delta; throttle_delta].');
end
if numel(mv_lat) ~= 2
    error('mv_lat must be [aileron_delta; rudder_delta].');
end

cmd.elevator = mv_lon(1) + TD(idx).elevator - TD(base_idx).elevator;
cmd.throttle = mv_lon(2) + TD(idx).throttle - TD(base_idx).throttle;
cmd.aileron  = mv_lat(1) + TD(idx).aileron  - TD(base_idx).aileron;
cmd.rudder   = mv_lat(2) + TD(idx).rudder   - TD(base_idx).rudder;

cmd.lon = [cmd.elevator; cmd.throttle];
cmd.lat = [cmd.aileron; cmd.rudder];

end

function idx = local_check_idx(TD, idx)
if ~isscalar(idx) || idx < 1 || idx > numel(TD) || idx ~= round(idx)
    error('idx must be an integer in the range 1:numel(TD).');
end
idx = double(idx);
end
