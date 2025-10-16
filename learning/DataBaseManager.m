classdef DataBaseManager < handle
% This class takes care of the SQLite communication from python HTTP server
% and SQLite table

%%%%%%%%%%%%%%%
% This class still needs to be updated to a better table for more efficient
% transmission of data (this requires updating the python script as well)
%%%%%%%%%%%%%%%

    properties(SetAccess=immutable)
        dbfile % path to SQLite database 
        conn % connection to SQLite table
    end

    properties

    end

    methods

        % Constructor
        function obj = DataBaseManager(databaseFileName)
            
        % Setting up the connection to the database
        obj.dbfile = fullfile(pwd, databaseFileName);
        obj.conn = sqlite(dbfile, 'connect');
            

        end

        function [record, obj] = GetLatestTransform(obj)
    
            % Query to see if the table is not null 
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

            % Check to see if the connection is still secure
            if isempty(obj.conn) || ~isopen(obj.conn)
                error('DatabaseError:ConnectionClosed', ...
                      'The SQLite connection (obj.conn) is not open. Please connect before querying.');
            end

            T = fetch(obj.conn, query);
            
            % Check to see if anything returned from the fetch
            % If so return the table obtained from the database as a struct
            if isempty(T)
                record = struct('status', 'false');
            else
                record = table2struct(T(1,:), 'ToScalar', true); 
                record.status = 'true';
            end
        end

        % Should return the max id of the specified table
        function [id, obj] = GetMaxID(table, obj)
            sql = sprintf('SELECT COALESCE(MAX(id), 0) AS maxID FROM %s', table);
            result = fetch(obj.conn,sql);
            id = double(result.maxID);
        end

        % Method to handle gripper commands
        % Returns processed (boolean) that is true if command went through
        % False if not
        function [processed, obj] = HandleGripperCommands(robot, record)
        
            processed = false;

            % First check to see if record is valid
            if isempty(record) || ~isstruct(record)
                return;
            end

            % Candidate field names to check (order matters: prefer
            % EE_state if present
            candidates = {'EE_state', 'EE', 'gripper', 'ee', 'ee_state', 'EEstate'};

            % value holds the command if found
            value = [];
            for k = 1:numel(candidates)
                fname = candidates{k};
                if isfield(record, fname)
                    % use getfield to avoid dot-name error
                    try 
                        value = getfield(record, fname);
                        break;
                    catch
                        warning('Gripper command not found or none specified.');
                        value = [];
                        return
                    end
                end
            end

            % Check to see if the value is a table cell (possible from
            % table2struct), unwrap if so
            if iscell(val) && numel(value) == 1
                value = value{1};
            end

            % convert numeric-like strings to number
            s = NaN;
            if isnumeric(value)
                s = double(value);
            elseif ischar(value) || isstring(value)
                s = str2double(string(value));
            else
                % try to coerce other types
                try
                    s = double(value);
                catch 
                    s = NaN;
                end
            end

            if isnan(s)
                warning(['HandleGripperCommands: found gripper filed but could' ...
                    ' not parse numeric value. value class = %s\n'], class(value));
                return 
            end

            % Attempt to write gripper state to DB (best effort) 
            try 
                InsertRecord('gripper_state', {'EE'}, {s});
            catch dbErr
                fprintf('Warning: InsertRecord(gripper_state) failed: %s\n', dbErr.message);
            end

            % Map to tool value ( keep your original mapping)
            if s == 1
                toolValue = 1.0; % open
                actionString = 'open';
            else
                toolValue = -0.4; % close
                acionString = 'close';
            end

            % send tool command to robot (safe call)
            try 
                ok = robot.SendToolCommand(int32(2), 0, toolValue);
                if ok
                    fprintf(['HandleGripperCommands: sent gripper %s command ' ...
                        'to robot.\n'], actionString);
                else
                    fprintf(['HandleGripperCommands: robot API reported failure sending' ...
                        '%s.\n'], actionString);
                end
            catch robotErr
                fprintf('HandleGripperCommands: exception sending robot: %s\n', robotErr.message);
            end

            processed = true;
            
        end


        % Method to insert a row into SQLite table
        %   - columns: cell array of column names, e.g. {'json_points'}
        %   - values: cell array of values (numbers, strings, logicals). Use {} to represent NULL.
        %
        % NOTE: This builds a literal SQL string. It escapes single quotes in strings by doubling them.
        %       For fully hardened code, use a DB API that supports parameter binding.
        function [ok, obj] = InsertRecord(table, columns, values, obj)

            ok = false;

            try 
                if ~iscell(columns)
                    error('columns must be a cell array of column names');
                end
                if ~iscell(values)
                    error('values must be a cell array of values');
                end
                if numel(columns) ~= numel(values)
                    error('Number of columns and values must match');
                end

                valueLiterals = cell(1, numel(values));
                for i = 1:numel(values)
                    v = values{i};
                    % treat empty arrasy or empty string as NULL
                    if isempty(v)
                        valueLiterals{i} = 'NULL';
                    elseif isnumeric(v) && isscalar(v)
                        % numeric scalar (including doubles/ints)
                        % use full precision to avoid rounding suprises
                        valueLiterals{i} = num2str(v, '%.15g');
                    elseif islogical(v) && isscalar(v)
                        % logical -> 0 or 1
                        valueLiterals{i} = num2str(double(v));
                    else
                        % anything else -> convert to string and escape
                        % single quotes
                        s = char(string(v));
                        s = strrep(s, '''', '''''');   % escape single quote by doubling
                        valueLiterals{i} = ['''' s '''']; % wrap in single quotes
                    end
                end

                columnList = strjoin(columns, ',');
                valuesList = strjoin(valueLiterals, ',');
                sql = sprintf('INSERT INTO %s (%s) VALUES (%s);', table, ...
                    columnList, valuesList);

                exec(obj.conn, sql);
                ok = true;
            catch ME 
                warning('InsertRecord failed: %s\nSQL: %s', ME, mat2str(sql));
                ok = false;
            end
            
        end

        function [startPoint, endPoint, constrFromAR, obj] = ExtractWaypointsFromJson(json, transform, obj)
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
            constrFromAR = [lr; ur; ul; ll];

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
                    startPoint = [xOR + transform.ax, -xOR + transform.ay]; % placeholder but we need full fill
                    % But previous mapping was:
                    start_x = zOR + transform.ax;
                    start_y = -xOR + transform.ay;
                    start_z = yOR + transform.az;
                    end_x = zEE + transform.ax;
                    end_y = -xEE + transform.ay;
                    end_z = yEE + transform.az;
                    startPoint = [start_x, start_y, start_z];
                    endPoint = [end_x, end_y, end_z];
                else
                    % even id: EE -> origin
                    start_x = zEE + transform.ax;
                    start_y = -xEE + transform.ay;
                    start_z = yEE + transform.az;
                    end_x = zOR + transform.ax;
                    end_y = -xOR + transform.ay;
                    end_z = yOR + transform.az;
                    startPoint = [start_x, start_y, start_z];
                    endPoint = [end_x, end_y, end_z];
                end
            else
                % fallback: if EE values exist use origin->EE
                if ~isnan(xOR) && ~isnan(xEE)
                    startPoint = [zOR + transform.ax, -xOR + transform.ay, yOR + transform.az];
                    endPoint   = [zEE + transform.ax, -xEE + transform.ay, yEE + transform.az];
                else
                    % ultimate fallback: zeros
                    startPoint = [0,0,0];
                    endPoint = [0,0,0];
                end
            end

        end
    

    end

end