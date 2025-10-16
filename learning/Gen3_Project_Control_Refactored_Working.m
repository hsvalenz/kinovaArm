%% Kinova Gen3 Robot Control with SQLite & HoloLens Integration
% This script controls a Kinova Gen3 robotic arm through SQLite database
% communication with a HoloLens application. No PHP or web servers.
%MATLAB
%% Clear workspace and initialize database schema
clear; clc; close all;

dbfile = fullfile(pwd, 'kinova_control.db');
% if you need to create the database over again, run this line before
% running connect
%conn = sqlite(dbfile, 'create');

conn = sqlite(dbfile, 'connect');  % open or create if needed
T = fetch(conn, 'SELECT * FROM decision');  % Replace with any table name
disp(T);

schema = {
    [ ...
    'CREATE TABLE IF NOT EXISTS lastframe_transform (' ...
    'id INTEGER PRIMARY KEY AUTOINCREMENT, ' ...
    'name TEXT, ' ...
    'posx REAL, posy REAL, posz REAL, ' ...
    'rotx REAL, roty REAL, rotz REAL, ' ...
    'posx1 REAL, posy1 REAL, posz1 REAL, ' ...
    'rotx1 REAL, roty1 REAL, rotz1 REAL, ' ...
    'gripper INTEGER, ' ...
    'go_rot11 REAL, go_rot12 REAL, go_rot13 REAL, go_rot14 REAL, ' ...
    'go_rot21 REAL, go_rot22 REAL, go_rot23 REAL, go_rot24 REAL, ' ...
    'go_rot31 REAL, go_rot32 REAL, go_rot33 REAL, go_rot34 REAL, ' ...
    'go_rot41 REAL, go_rot42 REAL, go_rot43 REAL, go_rot44 REAL, ' ...
    'origin_rot11 REAL, origin_rot12 REAL, origin_rot13 REAL, origin_rot14 REAL, ' ...
    'origin_rot21 REAL, origin_rot22 REAL, origin_rot23 REAL, origin_rot24 REAL, ' ...
    'origin_rot31 REAL, origin_rot32 REAL, origin_rot33 REAL, origin_rot34 REAL, ' ...
    'origin_rot41 REAL, origin_rot42 REAL, origin_rot43 REAL, origin_rot44 REAL, ' ...
    'l_rx REAL, l_ry REAL, l_rz REAL, ' ...
    'l_lx REAL, l_ly REAL, l_lz REAL, ' ...
    'u_rx REAL, u_ry REAL, u_rz REAL, ' ...
    'u_lx REAL, u_ly REAL, u_lz REAL' ...
    ');' ...
    ];
    'CREATE TABLE IF NOT EXISTS decision (id INTEGER PRIMARY KEY AUTOINCREMENT, str TEXT, status TEXT DEFAULT ''true'');';
    'CREATE TABLE IF NOT EXISTS gripper_state (id INTEGER PRIMARY KEY AUTOINCREMENT, EE INTEGER);';
    'CREATE TABLE IF NOT EXISTS path_points (id INTEGER PRIMARY KEY AUTOINCREMENT, json_points TEXT);';
    'CREATE TABLE IF NOT EXISTS moving_points (id INTEGER PRIMARY KEY AUTOINCREMENT, new_path TEXT, status TEXT DEFAULT ''true'');';
    'CREATE TABLE IF NOT EXISTS status_info (id INTEGER PRIMARY KEY AUTOINCREMENT, robo TEXT, motion TEXT, IK TEXT);'
};
try
    % Add column (if not present)
    exec(conn, "ALTER TABLE lastframe_transform ADD COLUMN status TEXT DEFAULT 'true'");
    % Set existing rows (if any) to 'true' where NULL
    exec(conn, "UPDATE lastframe_transform SET status='true' WHERE status IS NULL");
    fprintf('Migration: added/initialized status column.\n');
catch ME
    fprintf('Migration warning (might already exist): %s\n', ME.message);
end
% Apply schema (run each CREATE TABLE IF NOT EXISTS)
for i = 1:numel(schema)
    exec(conn, schema{i});
end

close(conn);

fprintf('Schema applied / ensured. Database: %s\n', dbfile);

%% Configuration Parameters
config.database.dbfile = dbfile;

config.robot.ip_address = '192.168.1.10';
config.robot.username   = 'admin';
config.robot.password   = 'admin';

config.transform.ax = 0.62; 
config.transform.ay = 1.055;
config.transform.az = -0.095;

config.path.dt       = 0.25;
config.path.max_time = 25;
config.path.timestamp = 0:0.001:config.path.max_time;
config.path.epsilon  = 0.05;

state = struct(...
    'lastTransID',0, 'lastDecID',0, 'lastMoveID',0, 'previousDecID',0, 'CurrentMoveID',0, ...
    'currentDecID', 0 ...
);
auto_struct = struct('first_gripper_action',[],'first_motion',[],'second_gripper_action',[],'second_motion',[]);

%% Initialize IDs
state.lastTransID = getMaxID(dbfile,'lastframe_transform');
state.lastDecID   = getMaxID(dbfile,'decision');
state.lastMoveID  = getMaxID(dbfile,'moving_points');
state.CurrentMoveID = state.lastMoveID;
state.currentDecID = state.lastDecID;
state.previousDecID = state.lastDecID; 

%% Connect to Robot
gen3Kinova = connectToRobot(config.robot);

%% Main Control Loop
fprintf('Starting main control loop...\n');
if ~isfield(state, 'userDecision'), state.userDecision = ''; end

while true
    % 1) Fetch new transform
    rec = getLatestTransform(dbfile);

    if strcmp(rec.status,'true') && rec.id>state.lastTransID
        % process rec
        state.lastTransID = rec.id;
        if handleGripperCommands(dbfile, gen3Kinova, rec)
            continue;
        end
        [startpt,endpt,constr] = extractWaypointsFromJson(rec, config.transform);
        writematrix(constr,'constr.txt','Delimiter','tab');

        [points,xx,yy,zz] = generateRRTPath('constr.txt',startpt,endpt,config.path);
        pointsAR = [-yy+config.transform.ay, zz-config.transform.az, xx-config.transform.ax];
        sendPathToHoloLens(dbfile, pointsAR);
        [gen3, ik, ee] = setupRobotModel();
        initial_config = gen3.homeConfiguration;
        
        % Calculate orientation transforms from the current DB record (rec)
        % NOTE: make sure 'rec' is the JSON struct you read earlier from DB (same name used in your loop)
        
        [T_home_ref, T_des_ref, rotation_matrices] = calculateOrientationTransforms(gen3, initial_config, rec, ee, startpt, endpt);
        
        
        [qs, q_info] = computeInverseKinematics(gen3, ik, ee, points, initial_config, rotation_matrices);
        visualizeRobotPath(gen3,qs,points);
        str = waitForUserDecision(dbfile, state);
        if str~='y', continue; 
        end
        [qs_deg, vel, acc] = generateJointTrajectory(qs, config.path);
        executeRobotTrajectory(gen3Kinova, qs_deg, vel, acc, config, state, auto_struct, points, xx, yy, zz);
    else
        pause(0.1);
    end
   
end

%% Automation Loop
% This section will run automation sequences if configured
if ~isempty(auto_struct.first_gripper_action) && ~isempty(auto_struct.second_gripper_action) && ...
   ~isempty(auto_struct.second_motion) && ~isempty(auto_struct.first_motion)
    
    while true
        % Execute automation sequence
        if ~executeAutomationSequence(gen3Kinova, auto_struct, config, state)
            break;
        end
        
        % Break automation if requested (auto_bool check replaced with break condition)
        % This would typically be controlled by a database value
        % if auto_bool == 1
        %    break
        % end
    end
else
    disp('Cannot automate - incomplete automation sequence');
end

%% Finalize robot position
% Return robot to home position and close/open gripper
finalizeRobotPosition(gen3Kinova);

%% Helper Functions
%% Functions
function rec = getLatestTransform(dbfile)
    conn = sqlite(dbfile,'connect');
    query = [
    'SELECT ' ...
    'name, ' ...
    'IFNULL(posx, 0) AS posx, IFNULL(posy, 0) AS posy, IFNULL(posz, 0) AS posz, ' ...
    'IFNULL(rotx, 0) AS rotx, IFNULL(roty, 0) AS roty, IFNULL(rotz, 0) AS rotz, ' ...
    'IFNULL(posx1, 0) AS posx1, IFNULL(posy1, 0) AS posy1, IFNULL(posz1, 0) AS posz1, ' ...
    'IFNULL(rotx1, 0) AS rotx1, IFNULL(roty1, 0) AS roty1, IFNULL(rotz1, 0) AS rotz1, ' ...
    'IFNULL(gripper, 0) AS gripper, ' ...
    'IFNULL(go_rot11, 0) AS go_rot11, IFNULL(go_rot12, 0) AS go_rot12, IFNULL(go_rot13, 0) AS go_rot13, IFNULL(go_rot14, 0) AS go_rot14, ' ...
    'IFNULL(go_rot21, 0) AS go_rot21, IFNULL(go_rot22, 0) AS go_rot22, IFNULL(go_rot23, 0) AS go_rot23, IFNULL(go_rot24, 0) AS go_rot24, ' ...
    'IFNULL(go_rot31, 0) AS go_rot31, IFNULL(go_rot32, 0) AS go_rot32, IFNULL(go_rot33, 0) AS go_rot33, IFNULL(go_rot34, 0) AS go_rot34, ' ...
    'IFNULL(go_rot41, 0) AS go_rot41, IFNULL(go_rot42, 0) AS go_rot42, IFNULL(go_rot43, 0) AS go_rot43, IFNULL(go_rot44, 0) AS go_rot44, ' ...
    'IFNULL(origin_rot11, 0) AS origin_rot11, IFNULL(origin_rot12, 0) AS origin_rot12, IFNULL(origin_rot13, 0) AS origin_rot13, IFNULL(origin_rot14, 0) AS origin_rot14, ' ...
    'IFNULL(origin_rot21, 0) AS origin_rot21, IFNULL(origin_rot22, 0) AS origin_rot22, IFNULL(origin_rot23, 0) AS origin_rot23, IFNULL(origin_rot24, 0) AS origin_rot24, ' ...
    'IFNULL(origin_rot31, 0) AS origin_rot31, IFNULL(origin_rot32, 0) AS origin_rot32, IFNULL(origin_rot33, 0) AS origin_rot33, IFNULL(origin_rot34, 0) AS origin_rot34, ' ...
    'IFNULL(origin_rot41, 0) AS origin_rot41, IFNULL(origin_rot42, 0) AS origin_rot42, IFNULL(origin_rot43, 0) AS origin_rot43, IFNULL(origin_rot44, 0) AS origin_rot44, ' ...
    'IFNULL(l_rx, 0) AS l_rx, IFNULL(l_ry, 0) AS l_ry, IFNULL(l_rz, 0) AS l_rz, ' ...
    'IFNULL(l_lx, 0) AS l_lx, IFNULL(l_ly, 0) AS l_ly, IFNULL(l_lz, 0) AS l_lz, ' ...
    'IFNULL(u_rx, 0) AS u_rx, IFNULL(u_ry, 0) AS u_ry, IFNULL(u_rz, 0) AS u_rz, ' ...
    'IFNULL(u_lx, 0) AS u_lx, IFNULL(u_ly, 0) AS u_ly, IFNULL(u_lz, 0) AS u_lz, ' ...
    'status, ' ...
    'id ' ...
    'FROM lastframe_transform ' ...
    'WHERE status = ''true'' ' ...
    'ORDER BY id DESC ' ...
    'LIMIT 1'
];
    T = fetch(conn,query);
    close(conn);
    if isempty(T), rec=struct('status','false'); else rec=table2struct(T(1,:), 'ToScalar',true); rec.status='true'; end
end

function str = getUserDecision(dbfile,state)
    rec = getLatestRecord(dbfile,'decision',state.lastDecID);
    if strcmp(rec.status,'true')
        str = rec.str; state.lastDecID=rec.id;
    else
        str = 'n';
    end
end
function str = getNewPoints(dbfile,state)
    rec = getLatestRecord(dbfile,'moving_points',state.lastMoveID);
    if strcmp(rec.status,'true')
        str = rec.str; state.lastDecID=rec.id;
    else
        str = 'n';
    end
end

function str = waitForUserDecision(decision_url, state)
    % Wait for user decision to execute the movement
            dbfile = fullfile(pwd, 'kinova_control.db');
    while true 
        apidecision = getLatestRecord(dbfile,'decision',state.lastDecID);
        if strcmp(apidecision.status,'true')
            state.lastDecID=apidecision.id;
            if apidecision.str == 'y'
                break;
            else
            end
        end

    
    end
    state.previousDecID = state.lastDecID;
    str = apidecision.str;
end

%% — Replaces initializeDatabaseID / updateDatabaseID —
function id = getMaxID(dbfile, table)
    % Returns highest ID in table or 0 if empty
    conn = sqlite(dbfile, 'connect');
    sql = sprintf('SELECT COALESCE(MAX(id), 0) AS mid FROM %s', table);
    result = fetch(conn, sql);
    close(conn);
    id = double(result.mid);
end

function rec = getLatestRecord(dbfile, table, lastID)
    conn = sqlite(dbfile, 'connect');
    sql = sprintf('SELECT * FROM %s WHERE id > %d ORDER BY id ASC LIMIT 1', table, lastID);
    T = fetch(conn, sql);
    close(conn);
    if isempty(T)
        rec = struct('status','false');
    else
        rec = table2struct(T(1,:), 'ToScalar', true);
        rec.status = 'true';
    end
end

function ok = insertRecord(dbfile, table, cols, vals)
% insertRecord  Insert a row into a SQLite table.
%   ok = insertRecord(dbfile, table, cols, vals)
%   - cols: cell array of column names, e.g. {'json_points'}
%   - vals: cell array of values (numbers, strings, logicals). Use {} to represent NULL.
%
% NOTE: This builds a literal SQL string. It escapes single quotes in strings by doubling them.
%       For fully hardened code, use a DB API that supports parameter binding.

    conn = sqlite(dbfile, 'connect');
    ok = false;
    try
        if ~iscell(cols)
            error('cols must be a cell array of column names');
        end
        if ~iscell(vals)
            error('vals must be a cell array of values');
        end
        if numel(cols) ~= numel(vals)
            error('Number of columns and values must match');
        end

        valLiterals = cell(1, numel(vals));
        for i = 1:numel(vals)
            v = vals{i};
            % Treat empty arrays or empty strings as NULL
            if isempty(v)
                valLiterals{i} = 'NULL';
            elseif isnumeric(v) && isscalar(v)
                % numeric scalar (including doubles/ints)
                % Use full precision to avoid rounding surprises
                valLiterals{i} = num2str(v, '%.15g');
            elseif islogical(v) && isscalar(v)
                % logical -> 0 or 1
                valLiterals{i} = num2str(double(v));
            else
                % anything else -> convert to string and escape single quotes
                s = char(string(v));
                s = strrep(s, '''', '''''');   % escape single quote by doubling
                valLiterals{i} = ['''' s '''']; % wrap in single quotes
            end
        end

        colList = strjoin(cols, ',');
        valuesList = strjoin(valLiterals, ',');
        sql = sprintf('INSERT INTO %s (%s) VALUES (%s);', table, colList, valuesList);

        exec(conn, sql);
        ok = true;
    catch ME
        warning('insertRecord failed: %s\nSQL: %s', ME, mat2str(sql));
        ok = false;
    end
    close(conn);
end


%% — Gripper handling now writes to SQLite instead of PHP —
function processed = handleGripperCommands(dbfile, robot, rec)
% Robustly handle gripper commands coming from DB record.
% Accept a variety of field names produced by different inserts.
% Returns true if a gripper command was detected and processed.

    processed = false;

    % Basic validation
    if isempty(rec) || ~isstruct(rec)
        return;
    end

    % Candidate field names to check (order matters: prefer EE_state if present)
    candidates = {'EE_state','EE','gripper','ee','ee_state','EEstate'};

    val = [];   % will hold raw value (string or numeric) if found
    for k = 1:numel(candidates)
        fname = candidates{k};
        if isfield(rec, fname)
            % Use getfield to avoid dot-name error
            try
                val = getfield(rec, fname);
                break;
            catch
                val = [];
            end
        end
    end

    % Nothing found -> nothing to do
    if isempty(val)
        return;
    end

    % If the value is a table cell (possible from table2struct), unwrap it
    if iscell(val) && numel(val)==1
        val = val{1};
    end

    % Convert numeric-like strings to number
    s = NaN;
    if isnumeric(val)
        s = double(val);
    elseif ischar(val) || isstring(val)
        s = str2double(string(val));
    else
        % try to coerce other types
        try
            s = double(val);
        catch
            s = NaN;
        end
    end

    if isnan(s)
        fprintf('handleGripperCommands: found gripper field but could not parse numeric value. value class=%s\n', class(val));
        return;
    end

    % Only accept 0 or 1 for commands (adjust if you use other codes)
    if ~ismember(s, [0, 1])
        fprintf('handleGripperCommands: ignoring non-command value: %g\n', s);
        return;
    end

    % Attempt to write gripper state to DB (best effort)
    try
        insertRecord(dbfile, 'gripper_state', {'EE'}, {s});
    catch dbErr
        fprintf('Warning: insertRecord(gripper_state) failed: %s\n', dbErr.message);
    end

    % Map to tool value (keep your original mapping)
    if s == 1
        toolVal = 1.0;    % open
        actionStr = 'open';
    else
        toolVal = -0.4;   % close
        actionStr = 'close';
    end

    % Send tool command to robot (safe call)
    try
        ok = robot.SendToolCommand(int32(2), 0, toolVal);
        if ok
            fprintf('handleGripperCommands: sent gripper %s command to robot.\n', actionStr);
        else
            fprintf('handleGripperCommands: robot API reported failure sending %s.\n', actionStr);
        end
    catch robotErr
        fprintf('handleGripperCommands: exception sending to robot: %s\n', robotErr.message);
    end

    processed = true;
end

%% — Path sending now writes into path_points table —
function sendPathToHoloLens(dbfile, pointsAR)
    jp = jsonencode(pointsAR);
    insertRecord(dbfile, 'path_points', {'json_points'}, {jp});
end


%end of add

function gen3Kinova = connectToRobot(robot_config, status_url)
    % Connect to the Kinova Gen3 robot
    tic;
    while true
        try
            Simulink.importExternalCTypes(which('kortex_wrapper_data.h'));
            gen3Kinova = kortex();
            gen3Kinova.ip_address = robot_config.ip_address;
            gen3Kinova.user = robot_config.username;
            gen3Kinova.password = robot_config.password;
            isOk = gen3Kinova.CreateRobotApisWrapper();
            
            if isOk
                disp('Successfully connected to the robot!');
                break;
            else
                webwrite(status_url, jsonencode(struct('robo', 'y', 'motion', 'n', 'IK', 'n')));
                pause(5);
                webwrite(status_url, jsonencode(struct('robo', 'n', 'motion', 'n', 'IK', 'n')));
                disp('Failed to connect to the robot. Still trying to connect!');
                
                if toc > 120
                    error('Failed to establish a valid connection!');
                end
            end
        catch e
            fprintf('Error connecting to robot: %s\n', e.message);
            pause(5);
        end
    end
end

function insertPathPoints(dbfile, jsonPoints)
  conn = sqlite(dbfile, 'connect');
  exec(conn, 'INSERT INTO path_points (json_points) VALUES (?)', {jsonPoints});
  close(conn);
end

function [startpoint, endpoint, constr_from_AR] = extractWaypointsFromJson(json, transform)
% Robust extraction of waypoints and obstacle corners from DB record (json struct).
% Tries multiple field-name variants so this works whether keys are
% 'lr_z', 'lrz', 'l_rz', 'l_r_z', 'z1', etc.
%
% json - struct (from table2struct) or containers.Map-like result
% transform - struct with ax/ay/az offsets (config.transform)

    % Helper: try list of candidate field names, return first numeric value or default
    function val = getNumField(js, candidates, default)
        val = default;
        for i = 1:length(candidates)
            k = candidates{i};
            if isstruct(js) && isfield(js, k)
                v = js.(k);
            else
                % If json is a table row or map-like, try dynamic access
                try
                    v = js.(k);
                catch
                    v = [];
                end
            end
            if isempty(v), continue; end
            % Unwrap single-cell
            if iscell(v) && numel(v)==1
                v = v{1};
            end
            % Convert to numeric if possible
            if isnumeric(v)
                val = double(v); return;
            elseif isstring(v) || ischar(v)
                n = str2double(string(v));
                if ~isnan(n), val = n; return; end
            end
            % If it's an array with one element, try that
            if isvector(v) && numel(v)==1 && isnumeric(v)
                val = double(v); return;
            end
        end
    end

    % Helper: get string/id field safely
    function s = getStrField(js, candidates, default)
        s = default;
        for i=1:length(candidates)
            k = candidates{i};
            if isstruct(js) && isfield(js,k)
                v = js.(k);
            else
                try, v = js.(k); catch, v = []; end
            end
            if isempty(v), continue; end
            if iscell(v) && numel(v)==1, v = v{1}; end
            if ischar(v) || isstring(v)
                s = char(v); return;
            elseif isnumeric(v)
                s = char(string(v)); return;
            end
        end
    end

    % Common name variants for key groups
    % EE end-effector and origin coordinates (x,y,z)
    x_EE = getNumField(json, {'x_EE','xEE','x_ee','z_EE','xEE','x_Ee','x_end','x_e'}, NaN);
    y_EE = getNumField(json, {'y_EE','yEE','y_ee','y_end','y_e'}, NaN);
    z_EE = getNumField(json, {'z_EE','zEE','z_ee','z_end','z_e'}, NaN);

    x_origin = getNumField(json, {'x_origin','xOrigin','x_origin','x_o','x0','x_origin'}, NaN);
    y_origin = getNumField(json, {'y_origin','yOrigin','y_origin','y_o','y0'}, NaN);
    z_origin = getNumField(json, {'z_origin','zOrigin','z_origin','z_o','z0'}, NaN);

    % Sometimes your DB column names are posx, posy, posz (from PHP)
    if isnan(x_EE)
        x_EE = getNumField(json, {'posx','z_EE','z_EE','z_EE'}, NaN);
    end
    if isnan(y_EE)
        y_EE = getNumField(json, {'posy','x_EE','x_EE'}, NaN);
    end
    if isnan(z_EE)
        z_EE = getNumField(json, {'posz','y_EE','y_EE'}, NaN);
    end
    if isnan(x_origin)
        x_origin = getNumField(json, {'posx1','x_origin','x_origin'}, NaN);
    end
    if isnan(y_origin)
        y_origin = getNumField(json, {'posy1','y_origin'}, NaN);
    end
    if isnan(z_origin)
        z_origin = getNumField(json, {'posz1','z_origin'}, NaN);
    end

    % Rotation matrices - origin (OR) and goal (GO)
    % These might come as arrays 'or'/'go' or individual fields or_rot11 etc.
    or_vals = [];
    go_vals = [];

    % If JSON contains array fields 'or' or 'origin' or 'go'
    if isstruct(json) && isfield(json,'or')
        or_vals = json.or;
        if iscell(or_vals) && numel(or_vals)==1, or_vals = or_vals{1}; end
    elseif isstruct(json) && isfield(json,'origin')
        or_vals = json.origin;
    end
    if isstruct(json) && isfield(json,'go')
        go_vals = json.go;
        if iscell(go_vals) && numel(go_vals)==1, go_vals = go_vals{1}; end
    elseif isstruct(json) && isfield(json,'gr')
        go_vals = json.gr;
    end

    % If arrays are present and length 16, use them
    if isempty(or_vals) || numel(or_vals) ~= 16
        % Try to fetch individual or11..or44 or origin_rotXX or o11..o44 variants
        or_vals = [];
        for r = 1:4
            for c = 1:4
                k1 = sprintf('or%d%d', r, c);
                k2 = sprintf('o%d%d', r, c);
                k3 = sprintf('origin_rot%d%d', r, c);
                v = getNumField(json, {k1,k2,k3}, NaN);
                or_vals(end+1) = v; %#ok<AGROW>
            end
        end
    end

    if isempty(go_vals) || numel(go_vals) ~= 16
        go_vals = [];
        for r = 1:4
            for c = 1:4
                k1 = sprintf('go%d%d', r, c);
                k2 = sprintf('g%d%d', r, c);
                k3 = sprintf('go_rot%d%d', r, c);
                v = getNumField(json, {k1,k2,k3}, NaN);
                go_vals(end+1) = v; %#ok<AGROW>
            end
        end
    end

    % Obstacle corners - try many name variants
    lrx = getNumField(json, {'lr_x','lrx','lrx','l_rx','x1'}, NaN);
    lry = getNumField(json, {'lr_y','lry','lry','l_ry','y1'}, NaN);
    lrz = getNumField(json, {'lr_z','lrz','l_rz','l_r_z','z1'}, NaN);

    llx = getNumField(json, {'ll_x','llx','l_lx','ll_x','x2'}, NaN);
    lly = getNumField(json, {'ll_y','lly','l_ly','y2'}, NaN);
    llz = getNumField(json, {'ll_z','llz','l_lz','z2'}, NaN);

    urx = getNumField(json, {'ur_x','urx','u_rx','x3'}, NaN);
    ury = getNumField(json, {'ur_y','ury','u_ry','y3'}, NaN);
    urz = getNumField(json, {'ur_z','urz','u_rz','z3'}, NaN);

    ulx = getNumField(json, {'ul_x','ulx','u_lx','x4'}, NaN);
    uly = getNumField(json, {'ul_y','uly','u_ly','y4'}, NaN);
    ulz = getNumField(json, {'ul_z','ulz','u_lz','z4'}, NaN);

    % If some values are NaN, substitute sensible defaults (zeros) to avoid crashes
    fields = {'lrx','lry','lrz','llx','lly','llz','urx','ury','urz','ulx','uly','ulz'};
    vals_struct = {lrx,lry,lrz,llx,lly,llz,urx,ury,urz,ulx,uly,ulz};
    for i = 1:length(fields)
        if isnan(vals_struct{i})
            % set to 0 and warn (optional)
            vals_struct{i} = 0;
        end
    end
    lrx=vals_struct{1}; lry=vals_struct{2}; lrz=vals_struct{3};
    llx=vals_struct{4}; lly=vals_struct{5}; llz=vals_struct{6};
    urx=vals_struct{7}; ury=vals_struct{8}; urz=vals_struct{9};
    ulx=vals_struct{10}; uly=vals_struct{11}; ulz=vals_struct{12};

    % now compute startpoint and endpoint using the same logic as original script
    % determine which side is further (compare lr_z and ll_z)
    % ensure we have numeric values for comparison
    left_z = llz;
    right_z = lrz;
    if isnan(right_z), right_z = 0; end
    if isnan(left_z), left_z = 0; end

    if right_z > left_z
        % Right side is further than left side (original transformation mapping)
        lrx_t = right_z + 0.14 + transform.ax;
        lry_t = -getNumField(json, {'lr_x','lrx','l_rx','x1'}, 0) + transform.ay;
        lrz_t = getNumField(json, {'lr_y','lry','l_ry','y1'}, 0) - 0.20 + transform.az;

        llx_t = left_z - 0.14 + transform.ax;
        lly_t = -getNumField(json, {'ll_x','llx','ll_x','x2'}, 0) + transform.ay;
        llz_t = getNumField(json, {'ll_y','lly','ll_y','y2'}, 0) - 0.20 + transform.az;

        urx_t = getNumField(json, {'ur_x','urx','u_rx','x3'}, 0) + 0.14 + transform.ax;
        ury_t = -getNumField(json, {'ur_x','urx','u_rx','x3'}, 0) + transform.ay; % careful fallback
        urz_t = getNumField(json, {'ur_y','ury','u_ry','y3'}, 0) + 0.2 + transform.az;

        ulx_t = getNumField(json, {'ul_x','ulx','u_lx','x4'}, 0) - 0.14 + transform.ax;
        uly_t = -getNumField(json, {'ul_x','ulx','u_lx','x4'}, 0) + transform.ay;
        ulz_t = getNumField(json, {'ul_y','uly','u_ly','y4'}, 0) + 0.2 + transform.az;
    else
        % Left side is further than right side
        lrx_t = right_z - 0.14 + transform.ax;
        lry_t = -getNumField(json, {'lr_x','lrx','l_rx','x1'}, 0) + transform.ay;
        lrz_t = getNumField(json, {'lr_y','lry','l_ry','y1'}, 0) - 0.20 + transform.az;

        llx_t = left_z + 0.14 + transform.ax;
        lly_t = -getNumField(json, {'ll_x','llx','ll_x','x2'}, 0) + transform.ay;
        llz_t = getNumField(json, {'ll_y','lly','ll_y','y2'}, 0) - 0.20 + transform.az;

        urx_t = getNumField(json, {'ur_x','urx','u_rx','x3'}, 0) - 0.14 + transform.ax;
        ury_t = -getNumField(json, {'ur_x','urx','u_rx','x3'}, 0) + transform.ay;
        urz_t = getNumField(json, {'ur_y','ury','u_ry','y3'}, 0) + 0.2 + transform.az;

        ulx_t = getNumField(json, {'ul_x','ulx','u_lx','x4'}, 0) + 0.14 + transform.ax;
        uly_t = -getNumField(json, {'ul_x','ulx','u_lx','x4'}, 0) + transform.ay;
        ulz_t = getNumField(json, {'ul_y','uly','u_ly','y4'}, 0) + 0.2 + transform.az;
    end

    % Build constr array (4x3) as in original
    lr = [lrx_t, lry_t, lrz_t];
    ll = [llx_t, lly_t, llz_t];
    ur = [urx_t, ury_t, urz_t];
    ul = [ulx_t, uly_t, ulz_t];
    constr_from_AR = [lr; ur; ul; ll];

    % Decide start and end points based on record id parity (if id field exists)
    rec_id = NaN;
    if isfield(json, 'id')
        rec_id = getNumField(json, {'id'}, NaN);
    elseif isfield(json, 'ID')
        rec_id = getNumField(json, {'ID'}, NaN);
    end

    % find EE/origin values (use either EE or origin names)
    % earlier code used z_EE and z_origin fields; check both
    zEE = getNumField(json, {'z_EE','zEE','z_ee','zEE'}, NaN);
    xEE = getNumField(json, {'x_EE','xEE','x_ee'}, NaN);
    yEE = getNumField(json, {'y_EE','yEE','y_ee'}, NaN);

    zOR = getNumField(json, {'z_origin','zOrigin','z_origin','z_origin'}, NaN);
    xOR = getNumField(json, {'x_origin','xOrigin','x_origin'}, NaN);
    yOR = getNumField(json, {'y_origin','yOrigin','y_origin'}, NaN);

    % Some payloads store EE as posx/posy/posz and origin as posx1/posy1/posz1
    if isnan(zEE)
        zEE = getNumField(json, {'z_EE','posz','z_EE'}, NaN);
    end
    if isnan(xEE)
        xEE = getNumField(json, {'posx','x_EE'}, NaN);
    end
    if isnan(yEE)
        yEE = getNumField(json, {'posy','y_EE'}, NaN);
    end
    if isnan(zOR)
        zOR = getNumField(json, {'posz1','z_origin','z_origin'}, NaN);
    end
    if isnan(xOR)
        xOR = getNumField(json, {'posx1','x_origin'}, NaN);
    end
    if isnan(yOR)
        yOR = getNumField(json, {'posy1','y_origin'}, NaN);
    end

    % Finally set startpoint and endpoint according to parity or fallback order
    if ~isnan(rec_id)
        if rem(rec_id,2) == 1
            % odd id: origin -> EE
            startpoint = [xOR + transform.ax, -xOR + transform.ay]; % placeholder but we need full fill
            % But previous mapping was:
            start_x = zOR + transform.ax;
            start_y = -xOR + transform.ay;
            start_z = yOR + transform.az;
            end_x = zEE + transform.ax;
            end_y = -xEE + transform.ay;
            end_z = yEE + transform.az;
            startpoint = [start_x, start_y, start_z];
            endpoint = [end_x, end_y, end_z];
        else
            % even id: EE -> origin
            start_x = zEE + transform.ax;
            start_y = -xEE + transform.ay;
            start_z = yEE + transform.az;
            end_x = zOR + transform.ax;
            end_y = -xOR + transform.ay;
            end_z = yOR + transform.az;
            startpoint = [start_x, start_y, start_z];
            endpoint = [end_x, end_y, end_z];
        end
    else
        % fallback: if EE values exist use origin->EE
        if ~isnan(xOR) && ~isnan(xEE)
            startpoint = [zOR + transform.ax, -xOR + transform.ay, yOR + transform.az];
            endpoint   = [zEE + transform.ax, -xEE + transform.ay, yEE + transform.az];
        else
            % ultimate fallback: zeros
            startpoint = [0,0,0];
            endpoint = [0,0,0];
        end
    end
end


function [points, xx, yy, zz] = generateRRTPath(obstacleFilename, startpoint, endpoint, path_config)
    % Generate a path between waypoints using RRT algorithm
    
    % Load constraint file
    constr = load(obstacleFilename);
    
    % Initialize RRT with initial settings
    rrt = RrtPlanner(25, 3, 1, constr);
    rrt.SetStart(startpoint);
    rrt.SetGoal(endpoint);
    rrt.SetUpDataStructures();
    rrt.Run();
    delete(rrt);
    
    % Reinitialize RRT with final settings
    seedsPerAxis = 7;
    treesMax = seedsPerAxis^3 * 3 + 2;
    rrt = RrtPlanner(treesMax, seedsPerAxis, obstacleFilename, constr);
    rrt.drawingSkipsPerDrawing = 30;
    rrt.SetStart(startpoint);
    rrt.SetGoal(endpoint);
    rrt.SetUpDataStructures();
    rrt.Run();
    
    % Extract raw path
    x_path0 = rrt.smoothedPath(:, 1)';
    y_path0 = rrt.smoothedPath(:, 2)';
    z_path0 = rrt.smoothedPath(:, 3)';
    
    % Remove redundant points
    epsilon = path_config.epsilon;
    dx = diff(x_path0);
    dy = diff(y_path0);
    dz = diff(z_path0);
    remove_indices = [false, (abs(dx) < epsilon) & (abs(dy) < epsilon) & (abs(dz) < epsilon)];
    
    x_path = x_path0(~remove_indices)';
    y_path = y_path0(~remove_indices)';
    z_path = z_path0(~remove_indices)';
    
    % Ensure the final point is preserved
    if x_path(end) ~= x_path0(end)
        x_path(end) = x_path0(end);
        y_path(end) = y_path0(end);
        z_path(end) = z_path0(end);
    end
    
    % Generate smooth path with non-linear spacing
    dt = path_config.dt;
    t = (0:dt:path_config.max_time)';
    theta = t * pi / (2 * t(end));
    tt = (1:length(x_path)) / length(x_path) * pi / 2;
    
    xx0 = interp1(tt, x_path, theta, 'cubic');
    yy0 = interp1(tt, y_path, theta, 'cubic');
    zz0 = interp1(tt, z_path, theta, 'cubic');
    
    % Remove NaN values
    validIndices = ~isnan(xx0) & ~isnan(yy0) & ~isnan(zz0);
    xx0_clean = xx0(validIndices);
    yy0_clean = yy0(validIndices);
    zz0_clean = zz0(validIndices);
    
    % Calculate arc length parameterization
    dx = diff(xx0_clean);
    dy = diff(yy0_clean);
    dz = diff(zz0_clean);
    arcLen = cumsum(sqrt(dx.^2 + dy.^2 + dz.^2));
    arcLength = [0; arcLen];
    s = arcLength / arcLength(end);
    
    % Create non-linear distribution
    s_uniform = linspace(0, 1, length(theta))';
    s_uniform = 0.5 - 0.5 * cos(pi * s_uniform);
    
    % Final interpolation
    xx = interp1(s, xx0_clean, s_uniform, 'linear', 'extrap');
    yy = interp1(s, yy0_clean, s_uniform, 'linear', 'extrap');
    zz = interp1(s, zz0_clean, s_uniform, 'linear', 'extrap');
    
    points = [xx, yy, zz];
end


function [gen3, ik, eeName] = setupRobotModel()
    % Set up the robot model and IK solver
    gen3 = loadrobot("kinovaGen3");
    gen3.DataFormat = 'column';
    eeName = 'EndEffector_Link';
    
    ik = inverseKinematics('RigidBodyTree', gen3);
    ik.SolverParameters.AllowRandomRestart = false;
end

function [T_home_ref, T_des_ref, rotation_matrices] = calculateOrientationTransforms(gen3, initial_config, json, eeName, startpoint, endpoint)
    % Calculate orientation transforms for start and end points
    
    % Extract rotation matrices from JSON
    if rem(double(json.id), 2) == 1
        % Odd ID - use origin rotation for start, EE rotation for end
        rot_start = [
    double(json.origin_rot11), double(json.origin_rot12), double(json.origin_rot13);
    double(json.origin_rot21), double(json.origin_rot22), double(json.origin_rot23);
    double(json.origin_rot31), double(json.origin_rot32), double(json.origin_rot33)
];

rot_end = [
    double(json.go_rot11), double(json.go_rot12), double(json.go_rot13);
    double(json.go_rot21), double(json.go_rot22), double(json.go_rot23);
    double(json.go_rot31), double(json.go_rot32), double(json.go_rot33)
];

    else
        % Even ID - use EE rotation for start, origin rotation for end
        rot_start = [
    double(json.go_rot11), double(json.go_rot12), double(json.go_rot13);
    double(json.go_rot21), double(json.go_rot22), double(json.go_rot23);
    double(json.go_rot31), double(json.go_rot32), double(json.go_rot33)
];
        
         rot_end = [
    double(json.origin_rot11), double(json.origin_rot12), double(json.origin_rot13);
    double(json.origin_rot21), double(json.origin_rot22), double(json.origin_rot23);
    double(json.origin_rot31), double(json.origin_rot32), double(json.origin_rot33)
];
    end
    
    % Transformation matrix for coordinate conversion
    transformation_mat = [0, 0, 1; 1, 0, 0; 0, 1, 0];
    
    % Get reference transforms
    T_home_ref = getTransform(gen3, pi*initial_config/180, eeName);
    T_des_ref = getTransform(gen3, pi*initial_config/180, eeName);
    
    % Calculate final transforms
    T_home_ref(1:3, 1:3) = transformation_mat * [rot_start(1,1), -rot_start(1,2), -rot_start(1,3);
                                                -rot_start(2,1), rot_start(2,2), rot_start(2,3);
                                                -rot_start(3,1), rot_start(3,2), rot_start(3,3)];
    T_home_ref(1:3, 4) = startpoint';
    
    T_des_ref(1:3, 1:3) = transformation_mat * [rot_end(1,1), -rot_end(1,2), -rot_end(1,3);
                                               -rot_end(2,1), rot_end(2,2), rot_end(2,3);
                                               -rot_end(3,1), rot_end(3,2), rot_end(3,3)];
    T_des_ref(1:3, 4) = endpoint';
    
    % Return rotation matrices for later use
    rotation_matrices = struct('start', rot_start, 'end', rot_end, 'transform', transformation_mat);
end

function [qs, q_info] = computeInverseKinematics(gen3, ik, eeName, points, initial_config, rotation_matrices)
    % Compute inverse kinematics for each point along the path
    
    % Extract quaternions for interpolation
    quat_home = quatnormalize(rotm2quat(rotation_matrices.transform * [
        rotation_matrices.start(1,1), -rotation_matrices.start(1,2), -rotation_matrices.start(1,3);
        -rotation_matrices.start(2,1), rotation_matrices.start(2,2), rotation_matrices.start(2,3);
        -rotation_matrices.start(3,1), rotation_matrices.start(3,2), rotation_matrices.start(3,3)
    ]));
    
    quat_des = quatnormalize(rotm2quat(rotation_matrices.transform * [
        rotation_matrices.end(1,1), -rotation_matrices.end(1,2), -rotation_matrices.end(1,3);
        -rotation_matrices.end(2,1), rotation_matrices.end(2,2), rotation_matrices.end(2,3);
        -rotation_matrices.end(3,1), rotation_matrices.end(3,2), rotation_matrices.end(3,3)
    ]));
    
    % Compute IK for starting position
    weights = [1, 1, 1, 1, 1, 1];
    [q_home_ref, ~] = ik(eeName, getTransform(gen3, pi*initial_config/180, eeName), weights, initial_config);
    q_home_ref = q_home_ref * 180 / pi;
    
    % Initialize variables
    numWaypoints = size(points, 1);
    numJoints = size(pi/180*q_home_ref, 1);
    qs = zeros(numWaypoints, numJoints);
    
    % Interpolate quaternions for each waypoint
    quats = zeros(numWaypoints, 4);
    for i = 1:numWaypoints
        s = (i - 1) / (numWaypoints - 1); % Interpolation factor [0, 1]
        quats(i, :) = quatinterp(quat_home, quat_des, s, 'slerp');
    end
    
    % Compute IK for each waypoint
    q_init = pi/180 * q_home_ref;
    q_info = struct('Status', 'success');
    
    for i = 1:numWaypoints
        T_des = eye(4);
        T_des(1:3, 4) = points(i, :)'; % Update position
        T_des(1:3, 1:3) = quat2rotm(quats(i, :)); % Update orientation
        
        [q_sol, q_info] = ik(eeName, T_des, weights, q_init);
        
        % Check if IK succeeded
        if isempty(q_sol) || ~strcmp(q_info.Status, "success")
            fprintf('Failed to compute IK for waypoint %d\n', i);
            break;
        end
        
        qs(i, :) = q_sol(1:numJoints);
        
        % Use the current solution as the initial guess for the next waypoint
        q_init = q_sol;
    end
end

function visualizeRobotPath(gen3, qs, points)
    % Visualize the robot and planned path
    figure(3);
    framesPerSecond = 30;
    r = robotics.Rate(framesPerSecond);
    
    for i = 1:12:size(qs, 1)
        show(gen3, qs(i, :)', 'PreservePlot', false);
        hold on;
        plot3(points(:, 1), points(:, 2), points(:, 3), '-g', 'LineWidth', 2);
        axis([-0.5 0.6 -0.4 0.4 0 1]);
        view([45, 0]);
        grid off;
        drawnow;
        waitfor(r);
    end
end


function [qs_deg, vel, acc, qs_deg_rev, vel_rev, acc_rev] = generateJointTrajectory(qs, path_config)
    % Generate joint trajectories including velocities and accelerations
    dt = path_config.dt;
    t = (0:dt:path_config.max_time)';
    
    % Forward trajectory
    qs_deg = qs * 180 / pi;
    
    % Reverse trajectory
    qs_deg_rev = flipud(qs) * 180 / pi;
    
    % Calculate velocities and accelerations for forward path
    vel = diff(qs_deg) / dt;
    vel = [zeros(1, size(vel, 2)); vel]; % Add zero initial velocity
    vel(end+1, :) = 0; % Add zero final velocity
    
    acc = diff(vel) / dt;
    acc = [zeros(1, size(acc, 2)); acc]; % Add zero initial acceleration
    acc(end+1, :) = 0; % Add zero final acceleration
    
    % Calculate velocities and accelerations for reverse path
    vel_rev = diff(qs_deg_rev) / dt;
    vel_rev = [zeros(1, size(vel_rev, 2)); vel_rev];
    vel_rev(end+1, :) = 0;
    
    acc_rev = diff(vel_rev) / dt;
    acc_rev = [zeros(1, size(acc_rev, 2)); acc_rev];
    acc_rev(end+1, :) = 0;
end

function success = executeRobotTrajectory(gen3Kinova, qs_deg, vel, acc, config, state, auto_struct, points, xx, yy, zz)
    % Execute the trajectory on the robot (with safe timestamps and wrapping)
    success = true;
    dbfile = fullfile(pwd, 'kinova_control.db');

   
    
    % Send robot to starting point (simple joint move)
    
    
    jointCmd = wrapTo360(qs_deg(1, :));
    constraintType = int32(0); % no_constraint
    speed = 0;                 % deg/s (unused with no_constraint)
    duration = 200;            % s

    isOk = gen3Kinova.SendJointAngles(jointCmd, constraintType, speed, duration);
    if ~isOk
        reportMotionError('http://192.168.5.1:5000');
        state.currentvideoid = getMaxID(dbfile, 'lastframe_transform');
        state.previouslyknownid = state.currentvideoid;
        success = false;
        return;
    end

    disp('Moving to starting position...');
    pause(0.1);

    % Wait for robot to reach starting position
    success = waitForSimplePositionReached(gen3Kinova, jointCmd);
    if ~success
        return;
    end
    %% ----------------- Prepare waypoints for simple joint moves -----------------
[isOk_fb, ~, actuatorFb_after, ~] = gen3Kinova.SendRefreshFeedback();
if ~isOk_fb
    error('RefreshFeedback failed before executing joint moves');
end
cur_pos = actuatorFb_after.position;

% Loop through waypoints, skipping any that are too close (<0.5°)
waypoint_idx = 1;
    if max(abs(qs_deg(waypoint_idx,:) - cur_pos)) < 0.5
        disp(['Skipping waypoint ', num2str(waypoint_idx), ' (too close to current position)']);
        waypoint_idx = waypoint_idx + 1;
    else
    end


% If all waypoints are too close
if waypoint_idx > size(qs_deg,1)
    disp('All waypoints are within tolerance of current position. Nothing to move.');
    return;
end

%% ----------------- Execute remaining waypoints as simple joint moves -----------------
    
    jointCmd = wrapTo360(qs_deg(100, :));
    constraintType = int32(0); % no_constraint
    speed = 0;                 % deg/s (unused with no_constraint)
    duration = 200;            % s

    isOk = gen3Kinova.SendJointAngles(jointCmd, constraintType, speed, duration);
    if ~isOk
        reportMotionError('http://192.168.5.1:5000');
        state.currentvideoid = getMaxID(dbfile, 'lastframe_transform');
        state.previouslyknownid = state.currentvideoid;
        success = false;
        return;
    end

    % Wait for robot to reach current waypoint
    success = waitForSimplePositionReached(gen3Kinova, qs_deg.');
    if ~success
        return;
    end

    % Update current position feedback for next iteration
    [isOk_fb, ~, actuatorFb_after, ~] = gen3Kinova.SendRefreshFeedback();
    if ~isOk_fb
        error('RefreshFeedback failed during joint moves');
    end
    cur_pos = actuatorFb_after.position;


disp('All waypoints executed successfully as simple joint moves.');
% 
%     % Get actual start feedback (use this as the reference for wrapping)
%     [isOk_fb, ~, actuatorFb_after, ~] = gen3Kinova.SendRefreshFeedback();
%     if ~isOk_fb
%         error('RefreshFeedback failed after reaching start position');
%     end
%     start_feedback = actuatorFb_after.position;   % 1x7 degrees
% 
%     % Wrap trajectory relative to the confirmed start
%     qs_deg_wrapped = wrapTrajectory(qs_deg, start_feedback);
% 
%     % Trim to matching lengths (use wrapped trajectory for everything)
%     timestamp_full = config.path.timestamp;      % original full vector (may be high-res)
%     minLen = min([size(qs_deg_wrapped,1), size(vel,1), size(acc,1)]);
%   [isOk_fb, ~, actuatorFb_after, ~] = gen3Kinova.SendRefreshFeedback();
% if isOk_fb
%     cur_pos = actuatorFb_after.position;
% 
%     % Loop until we find a waypoint farther than 0.5° tolerance
%     while ~isempty(qs_deg_wrapped) && max(abs(qs_deg_wrapped(1,:) - cur_pos)) < 0.5
%         qs_deg_wrapped = qs_deg_wrapped(2:end, :);
%         vel            = vel(2:end, :);
%         acc            = acc(2:end, :);
%         minLen = minLen - 1;
%         disp('Skipped first waypoint (too close to current position)');
%     end
% end
% 
%     % Build safe timestamps from config.path.dt and scale them to safe speeds
%     N = size(qs_deg_wrapped,1);
%     nominal_dt = config.path.dt;
%     if isempty(nominal_dt) || ~isnumeric(nominal_dt) || nominal_dt <= 0
%         nominal_dt = 0.25; % fallback
%     end
% 
%     % create simple uniform timestamps and shift start away from 0
%     start_offset = 0.5;           % keep small positive start offset
%     ts = (0:(N-1)) * nominal_dt;  % 0, dt, 2dt, ...
%     ts = ts + start_offset;       % 1 x N
% 
%     % scale timestamps so implied speeds are within allowed limit
%     max_allowed_speed = 25; % deg/s (tune if you need faster)
%     ts_safe = scale_timestamps_for_speed(qs_deg_wrapped, ts, max_allowed_speed);
% 
%     % final timestamp format expected by MEX: 1 x N row vector
%     timestamp = ts_safe(:)';     % ensure 1xN
% 
%     % Save motion data for automation (use wrapped trajectory and ts_safe)
% 
%     % Debug prints
%     fprintf('Sizes: qs_deg_wrapped = %s, vel = %s, acc = %s, timestamp = %s\n', ...
%         mat2str(size(qs_deg_wrapped)), mat2str(size(vel)), mat2str(size(acc)), mat2str(size(timestamp)));
%     fprintf('qs_deg_wrapped first row (start):  [%s]\n', num2str(qs_deg_wrapped(1,:), ' %.4f'));
%     fprintf('qs_deg_wrapped last row (end)  :  [%s]\n', num2str(qs_deg_wrapped(end,:), ' %.4f'));
%     fprintf('Timestamps first..last = %.3f .. %.3f  mean dt=%.3f\n', timestamp(1), timestamp(end), mean(diff(timestamp)));
%     vel_calc = [diff(qs_deg_wrapped)./diff(ts_safe'); zeros(1, size(qs_deg_wrapped,2))];
% acc_calc = [diff(vel_calc)./diff(ts_safe'); zeros(1, size(qs_deg_wrapped,2))];
%     % Send wrapped trajectory using safe timestamps
%     isOk = gen3Kinova.SendPreComputedTrajectory(qs_deg_wrapped', vel_calc', acc_calc', ts_safe, numel(ts_safe));
%     if ~isOk
%         reportMotionError('config.database.urls.status_info');
%         state.currentvideoid = updateDatabaseID(config.database.urls.transform);
%         state.previouslyknownid = state.currentvideoid;
%         success = false;
%         return;
%     end
% 
%     disp('Trajectory sent to robot. Executing...');
%     pause(0.25); % allow controller to accept and begin
% 
%     % Wait for robot to reach final target (use wrapped end point)
%     target = wrapTo360(qs_deg_wrapped(end, :));
%     success = waitForSimplePositionReached(gen3Kinova, target);
%     if ~success
%         return;
%     end
% 
    disp('End position reached successfully.');
    isOk = gen3Kinova.DestroyRobotApisWrapper();

end

% ---------------------- helper: wrapTrajectory ----------------------
function qs_deg_wrapped = wrapTrajectory(qs_deg, start_feedback)
    [N, M] = size(qs_deg);
    qs_deg_wrapped = zeros(N, M);

    % First waypoint: choose representation closest to start_feedback
    for j = 1:M
        d = qs_deg(1,j) - start_feedback(j);
        d = mod(d + 180, 360) - 180;           % signed diff in [-180,180]
        qs_deg_wrapped(1,j) = start_feedback(j) + d;
    end

    % For every later waypoint, pick the branch closest to previous waypoint
    for i = 2:N
        for j = 1:M
            d = qs_deg(i,j) - qs_deg_wrapped(i-1,j);
            d = mod(d + 180, 360) - 180;
            qs_deg_wrapped(i,j) = qs_deg_wrapped(i-1,j) + d;
        end
    end
end

% ---------------------- helper: scale_timestamps_for_speed ----------------------
function ts_fixed = scale_timestamps_for_speed(qs, ts, max_allowed_speed)
    % qs: N x M positions (degrees)
    % ts: 1 x N row timestamps (seconds)
    % returns ts_fixed: 1 x N row, start >= 0.5, and implied speeds <= max_allowed_speed

    ts = ts(:)'; % 1 x N
    N = size(qs,1);
    if numel(ts) ~= N
        % fallback: build uniform timestamps
        ts = (0:(N-1)) * 0.25;
    end
    if N < 2
        ts_fixed = ts; return;
    end

    % compute per-seg dt and implied speeds
    dt = diff(ts);
    dq = abs(diff(qs));   % (N-1) x joints
    % if dt contains zero or tiny values, rebuild
    if any(dt < 1e-6)
        rebuild = true;
    else
        implied = dq ./ dt(:); % broadcast dt across joints
        globalMaxImplied = max(implied(:));
        rebuild = globalMaxImplied > max_allowed_speed;
    end

    min_dt = 0.05;    % minimum allowed per-seg dt
    start_offset = 0.5;

    if rebuild
        % Build per-segment duration so no joint exceeds max_allowed_speed
        % required dt per segment = max_j (abs(dq_ij) / max_allowed_speed)
        req_dt_per_seg = max(dq ./ max_allowed_speed, [], 2);  % (N-1)x1
        req_dt_per_seg = max(req_dt_per_seg, min_dt);
        ts_rel = [0, cumsum(req_dt_per_seg')];
        ts_fixed = (ts_rel - ts_rel(1)) + start_offset;
    else
        % scale slightly if needed and ensure min_dt
        implied = dq ./ dt(:);
        globalMaxImplied = max(implied(:));
        scale = 1;
        if globalMaxImplied > max_allowed_speed
            scale = globalMaxImplied / max_allowed_speed * 1.05;
        end
        ts_fixed = (ts - ts(1)) * scale + start_offset;

        % enforce minimal dt
        dts = diff(ts_fixed);
        if min(dts) < min_dt
            extra_scale = min_dt / min(dts);
            ts_fixed = (ts_fixed - ts_fixed(1)) * extra_scale + start_offset;
        end
    end

    ts_fixed = ts_fixed(:)'; % ensure 1xN
end

function reportMotionError(status_url)
    % Report motion error to database
    % webwrite(status_url, jsonencode(struct('robo', 'n', 'motion', 'y', 'IK', 'n')));
    % webwrite(status_url, jsonencode(struct('robo', 'n', 'motion', 'n', 'IK', 'n')));
    disp('Motion command error reported to database');
end
function success = waitForRobotToReachPosition(gen3Kinova, target_position, config, state, points, xx, yy, zz, backgroundPool)
    % Wait for the robot to reach the target position
    success = true;
    dbfile = fullfile(pwd, 'kinova_control.db');

    while true
        if state.lastMoveID == state.CurrentMoveID
            % Check for new moving points data
            apiresponse_moving_points = getLatestRecord(dbfile,'path_points', state.lastMoveID);
            if strcmp(apiresponse_moving_points.status, "true")
                state.CurrentMoveID = str2double(apiresponse_moving_points.id);
            end
        else
            % Get current robot position
            [isOk, ~, actuatorFb, ~] = gen3Kinova.SendRefreshFeedback();
            if isOk
                % Get current end-effector position from forward kinematics
                gen3 = loadrobot("kinovaGen3");
                gen3.DataFormat = 'column';
                eeName = 'EndEffector_Link';
                current_point = getTransform(gen3, pi*actuatorFb.position'/180, eeName);
                current_point = current_point(1:3, 4)';
                
                % Find closest point on path
                differences = bsxfun(@minus, points, current_point);
                squaredDifferences = sum(differences .^ 2, 2);
                [~, closestIndex] = min(squaredDifferences);
                
                % Get updated moving points
                apiresponse_moving_points = getLatestRecord(dbfile,'moving_points', state.lastMoveID);
                
                % Calculate updated path
                nextIndex = min(closestIndex + 10, size(points, 1));
                run_moving_path = parfeval(backgroundPool, @calculateMovingPath, 3, config.transform.ax, config.transform.ay, config.transform.az, load('constr.txt'), points(nextIndex, :), points(end, :), xx, yy, zz, apiresponse_moving_points.new_path);
                
                % Process results when available
                if ismember(run_moving_path.State, {'queued', 'finished'})
                    [x_moving_path, y_moving_path, z_moving_path] = fetchOutputs(run_moving_path);
                    
                    % Convert to AR coordinates
                    pointsAR_moving = [-y_moving_path + config.transform.ay, 
                                       z_moving_path - config.transform.az, 
                                       x_moving_path - config.transform.ax];
                    
                    % Upload to database
                    %jsonPoints_moving = jsonencode(pointsAR_moving);
                    %webwrite(config.database.urls.update_points, 'json_points', jsonPoints_moving);
                    pause(0.35);
                    
                    % Update moving points ID
                    tic;
                    while true
                        apiresponse_moving_points = getLatestRecord(dbfile,'moving_points', state.lastMoveID);
                        if strcmp(apiresponse_moving_points.status, "true")
                            state.CurrentMoveID = str2double(apiresponse_moving_points.id);
                            state.lastmoveID = state.CurrentMoveID;
                            break; 
                        elseif toc > 1
                            error("Not connected to the database");
                        else
                            disp("Connecting to the database");
                            pause(0.3);
                        end
                    end
                end
            end
        end
        
        % Check if robot has reached target position
        [isOk, ~, actuatorFb, ~] = gen3Kinova.SendRefreshFeedback();
        if isOk
            % Check if all joints are within tolerance
            if max(abs(target_position - actuatorFb.position)) < 1
                return; % Target position reached
            end
        else
            % Report error if feedback failed
            reportMotionError('config.database.urls.status_info');
            
            % Update transform ID
            tic;
            while true
                apiresponse = getLatestTransform(dbfile);
                if strcmp(apiresponse.status, "true")
                    state.lastTransID = str2double(apiresponse.id);
                    state.break_main_loop = true;
                    break;
                elseif toc > 3
                    error("Not connected to the database");
                else
                    disp("Connecting to the database");
                    pause(1);
                end
            end
            
            success = false;
            return;
        end
    end
end

function [x_moving_path, y_moving_path, z_moving_path] = calculateMovingPath(ax, ay, az, constr, start_point, end_point, xx, yy, zz, new_path_flag)
    % Calculate a moving path for visualization
    % This function would replace the moving_path function called via parfeval
    
    % If new path is not requested, return the original path
    if ~str2double(new_path_flag)
        x_moving_path = xx;
        y_moving_path = yy;
        z_moving_path = zz;
        return;
    end
    
    % Otherwise, calculate a new path
    % For demonstration, this uses a simplified RRT path planning
    % In practice, you would implement the actual moving_path function logic
    writematrix(constr, 'temp_constr.txt', 'Delimiter', 'tab');
    points = pathPlanning('temp_constr.txt', start_point, end_point);
    
    % Extract coordinates
    x_moving_path = points(:, 1);
    y_moving_path = points(:, 2);
    z_moving_path = points(:, 3);
end

function success = executeAutomationSequence(gen3Kinova, auto_struct, config, state)
    % Execute the entire automation sequence
    success = true;
    
    %% First robot motion
    close all;
    figure;
    
    % Send robot to starting point of first motion
    jointCmd = wrapTo360(auto_struct.first_motion(1:7, 1)');
    constraintType = int32(0);
    speed = 0;
    duration = 200;
    
    isOk = gen3Kinova.SendJointAngles(jointCmd, constraintType, speed, duration);
    if ~isOk
        reportMotionError('config.database.urls.status_info');
        success = false;
        return;
    end
    
    disp('Moving to starting position for first motion...');
    pause(0.1);
    
    % Wait for robot to reach starting position
    if ~waitForSimplePositionReached(gen3Kinova, jointCmd, config.database.urls.status_info)
        success = false;
        return;
    end
    
    pause(0.1);
    
    % Execute first motion
    isOk = gen3Kinova.SendPreComputedTrajectory(...
        auto_struct.first_motion(1:7, :),...
        auto_struct.first_motion(8:14, :),...
        auto_struct.first_motion(15:21, :),...
        auto_struct.first_motion(22, :),...
        size(config.path.timestamp, 2));
    
    if ~isOk
        reportMotionError('config.database.urls.status_info');
        success = false;
        return;
    end
    
    disp('Executing first motion...');
    pause(0.1);
    
    % Wait for robot to reach end position of first motion 
    if ~waitForSimplePositionReached(gen3Kinova, wrapTo360(auto_struct.first_motion(1:7, end)'), config.database.urls.status_info)
        success = false;
        return;
    end
    
    pause(1);
    
    %% Second robot motion
    close all;
    figure;
    
    % Send robot to starting point of second motion
    jointCmd = wrapTo360(auto_struct.second_motion(1:7, 1)');
    isOk = gen3Kinova.SendJointAngles(jointCmd, constraintType, speed, duration);
    if ~isOk
        reportMotionError('config.database.urls.status_info');
        success = false;
        return;
    end
    
    disp('Moving to starting position for second motion...');
    pause(0.1);
    
    % Wait for robot to reach starting position
    if ~waitForSimplePositionReached(gen3Kinova, jointCmd, config.database.urls.status_info)
        success = false;
        return;
    end
    
    pause(0.1);
    
    % Execute second motion
    isOk = gen3Kinova.SendPreComputedTrajectory(...
        auto_struct.second_motion(1:7, :),...
        auto_struct.second_motion(8:14, :),...
        auto_struct.second_motion(15:21, :),...
        auto_struct.second_motion(22, :),...
        size(config.path.timestamp, 2));...
    
    if ~isOk
        reportMotionError('config.database.urls.status_info');
        success = false;
        return;
    end
    
    disp('Executing second motion...');
    pause(0.1);
    
    % Wait for robot to reach end position of second motion
    if ~waitForSimplePositionReached(gen3Kinova, wrapTo360(auto_struct.second_motion(1:7, end)'), config.database.urls.status_info)
        success = false;
        return;
    end
    
    pause(1);
    
    success = true;
end

function reached = waitForSimplePositionReached(gen3Kinova, target_position, varargin)
    % waitForSimplePositionReached - robust poll for robot reaching target
    %
    % usage:
    %   reached = waitForSimplePositionReached(gen3Kinova, target_position)
    %   reached = waitForSimplePositionReached(..., 'timeout', 15, 'poll', 0.05, 'tolDeg', 1.0)
    %
    p = inputParser;
    addParameter(p, 'timeout', 20);        % seconds
    addParameter(p, 'poll', 0.05);         % seconds between polls
    addParameter(p, 'tolDeg', 1.0);        % tolerance in degrees
    addParameter(p, 'debug', false);
    parse(p, varargin{:});
    timeoutSeconds = p.Results.timeout;
    pollInterval = p.Results.poll;
    tolDeg = p.Results.tolDeg;
    debugOn = true;

    reached = false;
    tstart = tic;
    lastPositions = []; % keep last N samples for debugging

    while toc(tstart) < timeoutSeconds
        [isOk, ~, actuatorFb, ~] = gen3Kinova.SendRefreshFeedback();
        fprintf('SendRefreshFeedback isOk=%d\n', isOk);

        if ~isOk
            % Log the failure with a timestamp and break
            fprintf('[%s] SendRefreshFeedback returned false (while waiting for position).\n', datestr(now,'HH:MM:SS.FFF'));
            % Optionally dump actuatorFb for debugging (do once)
            if debugOn
                disp('actuatorFb:'); disp(actuatorFb);
            end
            % Wait a bit in case it is transient and continue (or break if persistent)
            pause(0.1);
            % You can either continue (to try to recover) or break.
            % Here we continue so transient failures can recover:
            continue;
        end

        % --- Get current actuator positions robustly ---
        % actuatorFb.position might be a vector or nested fields; handle both:
        if isfield(actuatorFb, 'position')
            current = actuatorFb.position;
        else
            % try common alternative layouts:
            try
                % if it's an array of structs: actuatorFb(i).position
                if isstruct(actuatorFb) && numel(actuatorFb) > 1 && isfield(actuatorFb(1),'position')
                    current = zeros(1, numel(actuatorFb));
                    for i=1:numel(actuatorFb)
                        current(i) = actuatorFb(i).position;
                    end
                else
                    error('Unknown actuatorFb layout');
                end
            catch ME
                fprintf('Could not read actuator positions: %s\n', ME.message);
                if debugOn, disp(actuatorFb); end
                pause(pollInterval);
                continue;
            end
        end

        % store last few positions for diagnostic
        lastPositions = [lastPositions; current]; 
        if size(lastPositions,1) > 10, lastPositions(1,:) = []; end

        % If lengths differ, attempt to align by truncation or expand target
        if numel(current) ~= numel(target_position)
            if numel(current) > numel(target_position)
                target_positions_adj = [target_position, zeros(1, numel(current)-numel(target_position))];
            else
                target_positions_adj = target_position(1:numel(current));
            end
        else
            target_positions_adj = target_position;
        end

        % compute max angular difference (handles wrap-around)
        diffs = arrayfun(@(t,c) angleDifferenceDeg(t,c), target_positions_adj, current);
        maxdiff = max(abs(diffs));

        if debugOn
            fprintf('max angular diff = %.3f deg (tol %.3f). current=[%s]\n', ...
                    maxdiff, tolDeg, num2str(current, ' %.2f'));
        end

        if maxdiff < tolDeg
            fprintf('Target position reached. maxdiff=%.3f deg\n', maxdiff);
            reached = true;
            return;
        end

        pause(pollInterval);
    end

    % timeout reached
    fprintf('Timeout waiting for position (%.1f s). Last max diff = %.3f deg\n', timeoutSeconds, max(abs(arrayfun(@(t,c) angleDifferenceDeg(t,c), target_position(1:min(end,numel(current))), current))));
    if ~isempty(lastPositions)
        disp('Last positions (rows are recent samples):');
        disp(lastPositions);
    end
end

function d = angleDifferenceDeg(a, b)
    % returns minimal signed difference from b -> a in degrees (-180..180)
    % handles arbitrary inputs in degrees; adjust if your data is radians
    d = a - b;
    d = mod(d + 180, 360) - 180;
end


function finalizeRobotPosition(gen3Kinova)
    % Final sequence to properly position the robot and handle the gripper
    
    % Return robot to home position
    disp('Returning robot to home position...');
    % This would call your come_home, go_initial1, etc. functions
    % For demonstration, we'll use SendJointAngles to a safe position
    
    % Example home position (replace with your actual home position)
    homePosition = [0, 0, 0, 0, 0, 0, 0];
    isOk = gen3Kinova.SendJointAngles(homePosition, int32(0), 0, 200);
    if isOk
        disp('Robot returned to home position.');
    else
        disp('Failed to return robot to home position.');
    end
    
    % Close gripper
    sendGripperCommand(gen3Kinova, 2, 0, -0.4, 'close', '');
    disp('Gripper closed.');
    
    % Open gripper
    sendGripperCommand(gen3Kinova, 2, 0, 1, 'open', '');
    disp('Gripper opened.');
    
    % Return to zero position
    zeroPosition = [0, 0, 0, 0, 0, 0, 0];
    isOk = gen3Kinova.SendJointAngles(zeroPosition, int32(0), 0, 200);
    if isOk
        disp('Robot returned to zero position.');
    else
        disp('Failed to return robot to zero position.');
    end
end

function points = pathPlanning(constrFilename, startpoint, endpoint)
    % Path planning function used for calculating new paths
    % This is a simplified version of the original function
    
    % Load constraints
    constr = load(constrFilename);
    
    % Initialize RRT
    rrt = RrtPlanner(25, 3, 1, constr);
    rrt.SetStart(startpoint);
    rrt.SetGoal(endpoint);
    rrt.SetUpDataStructures();
    rrt.Run();
    
    % Get the planned path
    points = rrt.smoothedPath;
end