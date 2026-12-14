classdef MissionDefinition
    %MISSIONDEFINITION Data-only mission packages loaded alongside a world.
    % Conditions and dependency graphs are validated; files contain no code.
    methods (Static)
        function pack=load(file,world)
            if nargin<2, world=msp.defaultWorld(); end
            file=msp.MissionDefinition.text(file,'任务文件');
            if ~isfile(file), error('msp:InvalidMissionFile','找不到任务文件：%s',file); end
            try
                raw=jsondecode(fileread(file));
                pack=msp.MissionDefinition.validate(raw,world);
                if ~startsWith(file,filesep) && isempty(regexp(char(file),'^[A-Za-z]:[\\/]','once'))
                    file=string(fullfile(pwd,file));
                end
                [folder,name,extension]=fileparts(file);
                location=what(char(folder));
                if isempty(location), error('msp:InvalidMissionFile','无法解析任务目录：%s',folder); end
                pack.SourceFiles=string(fullfile(location(1).path,name+extension));
            catch ex
                error('msp:InvalidMissionFile','任务文件 %s 无效：%s',file,ex.message);
            end
        end

        function pack=loadStartup(world,startupFile)
            if nargin<1, world=msp.defaultWorld(); end
            root=fileparts(fileparts(mfilename('fullpath')));
            if nargin<2, startupFile=fullfile(root,'config','startup.json'); end
            config=jsondecode(fileread(startupFile));
            msp.MissionDefinition.object(config,'启动配置');
            if isfield(config,'MissionFiles')
                files=msp.MissionDefinition.textList(config.MissionFiles,'MissionFiles');
            elseif isfield(config,'MissionFile')
                files=msp.MissionDefinition.text(config.MissionFile,'MissionFile');
            else
                files=string(fullfile(root,'missions','default.json'));
            end
            base=string(fileparts(startupFile));
            if base=="", base=string(pwd); end
            folders=repmat(base,size(files));
            if isfield(world,'System') && isfield(world.System,'Metadata') && ...
                    isfield(world.System.Metadata,'MissionFiles')
                extra=msp.MissionDefinition.textList(world.System.Metadata.MissionFiles,'world.MissionFiles');
                files=[files extra];
                folders=[folders repmat(string(fileparts(world.System.SourceFile)),size(extra))];
            end
            if isempty(files), error('msp:InvalidMissionFile','启动配置或世界至少需要一个任务文件。'); end
            pack=[];
            for k=1:numel(files)
                file=char(files(k));
                if ~startsWith(file,filesep) && isempty(regexp(file,'^[A-Za-z]:[\\/]','once'))
                    if folders(k)==""
                        error('msp:InvalidMissionFile','相对任务文件缺少所属配置文件的目录：%s',file);
                    end
                    file=fullfile(folders(k),file);
                end
                item=msp.MissionDefinition.load(file,world);
                if isempty(pack), pack=item;
                else
                    pack.Missions=[pack.Missions item.Missions];
                    pack.SourceFiles=[pack.SourceFiles item.SourceFiles];
                end
            end
            ids=string({pack.Missions.Id});
            if numel(unique(ids))~=numel(ids)
                error('msp:InvalidMissionFile','任务文件之间存在重复的任务 ID。');
            end
        end

        function pack=validate(raw,world)
            if nargin<2, world=msp.defaultWorld(); end
            msp.MissionDefinition.object(raw,'任务包');
            if ~isfield(raw,'SchemaVersion') || ~isequal(raw.SchemaVersion,1)
                error('msp:InvalidMissionDefinition','任务包 SchemaVersion 必须为 1。');
            end
            if ~isfield(raw,'Missions'), error('msp:InvalidMissionDefinition','任务包缺少 Missions。'); end
            home=msp.ReferenceFrame.homeId(world); ids=home; names=string(world.Name);
            if isfield(world,'System')
                ids=string({world.System.Bodies.Id}); names=string({world.System.Bodies.Name});
            end
            values=msp.MissionDefinition.objects(raw.Missions,'Missions',64);
            missions=repmat(msp.MissionDefinition.missionTemplate(),1,numel(values));
            for k=1:numel(values)
                missions(k)=msp.MissionDefinition.mission(values{k},ids);
            end
            if numel(unique(string({missions.Id})))~=numel(missions)
                error('msp:InvalidMissionDefinition','任务 ID 不能重复。');
            end
            pack=struct('SchemaVersion',1,'Missions',missions,'HomeBodyId',home, ...
                'BodyIds',ids,'BodyNames',names,'SourceFiles',strings(1,0));
        end
    end

    methods (Static,Access=private)
        function result=mission(raw,bodyIds)
            msp.MissionDefinition.object(raw,'任务');
            result=msp.MissionDefinition.missionTemplate();
            result.Id=msp.MissionDefinition.identifier(msp.MissionDefinition.required(raw,'Id'),'任务 ID');
            result.Name=msp.MissionDefinition.text(msp.MissionDefinition.required(raw,'Name'),'任务名称');
            if isfield(raw,'Description'), result.Description=msp.MissionDefinition.text(raw.Description,'任务说明',true); end
            if isfield(raw,'Strategy'), result.Strategy=msp.MissionDefinition.text(raw.Strategy,'Strategy'); end
            if ~ismember(result.Strategy,["manual","orbit_return","flyby","orbit_body","land_body"])
                error('msp:InvalidMissionDefinition','不支持的自动执行策略：%s',result.Strategy);
            end
            if isfield(raw,'Target'), result.Target=msp.MissionDefinition.text(raw.Target,'Target'); end
            if ~ismember(result.Target,["home","selected",bodyIds])
                error('msp:InvalidMissionDefinition','任务目标不在当前世界中：%s',result.Target);
            end
            if isfield(raw,'TargetPeriapsisAltitude') && ~isempty(raw.TargetPeriapsisAltitude)
                value=raw.TargetPeriapsisAltitude;
                if ~(isnumeric(value) && isscalar(value) && isnan(value))
                    result.TargetPeriapsisAltitude=msp.MissionDefinition.number(value,'TargetPeriapsisAltitude',0);
                end
            end
            values=msp.MissionDefinition.objects(msp.MissionDefinition.required(raw,'Steps'),'Steps',32);
            steps=repmat(struct('Id',"",'Name',"",'Description',"",'Requires',strings(1,0), ...
                'Conditions',struct([]),'AnyConditions',struct([])),1,numel(values));
            for k=1:numel(values)
                step=values{k};
                steps(k).Id=msp.MissionDefinition.identifier(msp.MissionDefinition.required(step,'Id'),'步骤 ID');
                steps(k).Name=msp.MissionDefinition.text(msp.MissionDefinition.required(step,'Name'),'步骤名称');
                if isfield(step,'Description')
                    steps(k).Description=msp.MissionDefinition.text(step.Description,'步骤说明',true);
                end
                if isfield(step,'Requires'), steps(k).Requires=msp.MissionDefinition.textList(step.Requires,'Requires'); end
                count=0;
                for field=["Conditions","AnyConditions"]
                    if ~isfield(step,field) || isempty(step.(field)), continue; end
                    conditions=msp.MissionDefinition.objects(step.(field),field,16);
                    normalized=repmat(msp.MissionDefinition.conditionTemplate(),1,numel(conditions));
                    for j=1:numel(conditions)
                        normalized(j)=msp.MissionDefinition.condition(conditions{j},bodyIds);
                    end
                    steps(k).(field)=normalized; count=count+numel(conditions);
                end
                if count==0 || count>16
                    error('msp:InvalidMissionDefinition','每个步骤须包含 1 至 16 个条件。');
                end
            end
            stepIds=string({steps.Id});
            if numel(unique(stepIds))~=numel(stepIds)
                error('msp:InvalidMissionDefinition','同一任务内的步骤 ID 不能重复。');
            end
            resolved=false(1,numel(steps));
            for pass=1:numel(steps)
                for k=1:numel(steps)
                    requires=steps(k).Requires;
                    if any(~ismember(requires,stepIds)) || any(requires==steps(k).Id)
                        error('msp:InvalidMissionDefinition','步骤 %s 的依赖不存在或引用了自己。',steps(k).Id);
                    end
                    if all(ismember(requires,stepIds(resolved))), resolved(k)=true; end
                end
            end
            if ~all(resolved), error('msp:InvalidMissionDefinition','任务步骤依赖存在循环。'); end
            result.Steps=steps;
        end

        function result=condition(raw,bodyIds)
            result=msp.MissionDefinition.conditionTemplate();
            result.Kind=msp.MissionDefinition.text(msp.MissionDefinition.required(raw,'Kind'),'条件 Kind');
            boolean=["launched","orbit","entered_soi","exited_soi","landed","return_trajectory","chute", ...
                "outside_atmosphere","space_reached","orbit_recorded","bound_orbit","periapsis_clear", ...
                "descending","outbound"];
            numeric=["altitude","periapsis","apoapsis","surface_speed","vertical_speed","horizontal_speed","elapsed","fuel"];
            textual=["phase","reference"];
            if ~ismember(result.Kind,[boolean numeric textual])
                error('msp:InvalidMissionDefinition','未知任务条件：%s',result.Kind);
            end
            if isfield(raw,'Body'), result.Body=msp.MissionDefinition.text(raw.Body,'条件 Body'); end
            if ~ismember(result.Body,["target","home",bodyIds])
                error('msp:InvalidMissionDefinition','条件指定了未知天体：%s',result.Body);
            end
            if isfield(raw,'Op'), result.Op=msp.MissionDefinition.text(raw.Op,'条件 Op'); end
            if ~ismember(result.Op,["eq","ne","lt","le","gt","ge"])
                error('msp:InvalidMissionDefinition','条件比较符必须为 eq/ne/lt/le/gt/ge。');
            end
            if ismember(result.Kind,boolean)
                if isfield(raw,'Value')
                    value=raw.Value;
                    if ~((islogical(value) || isnumeric(value)) && isscalar(value) && ismember(value,[0 1]))
                        error('msp:InvalidMissionDefinition','布尔任务条件必须使用 true 或 false。');
                    end
                    result.Value=logical(value);
                end
                if ~ismember(result.Op,["eq","ne"])
                    error('msp:InvalidMissionDefinition','布尔条件只支持 eq/ne。');
                end
            elseif ismember(result.Kind,textual)
                result.Value=msp.MissionDefinition.text(msp.MissionDefinition.required(raw,'Value'),'条件 Value');
                if result.Kind=="phase" && ~ismember(result.Value,["pad","flight","landed","crashed"])
                    error('msp:InvalidMissionDefinition','无效的飞行阶段条件。');
                end
                if result.Kind=="reference" && ~ismember(result.Value,["target","home",bodyIds])
                    error('msp:InvalidMissionDefinition','无效的参考天体条件。');
                end
                if ~ismember(result.Op,["eq","ne"]), error('msp:InvalidMissionDefinition','文字条件只支持 eq/ne。'); end
            else
                result.Value=msp.MissionDefinition.number(msp.MissionDefinition.required(raw,'Value'),'条件 Value',-Inf);
            end
            if isfield(raw,'HoldSeconds')
                result.HoldSeconds=msp.MissionDefinition.number(raw.HoldSeconds,'HoldSeconds',0);
            end
        end

        function value=missionTemplate()
            value=struct('Id',"",'Name',"",'Description',"",'Strategy',"manual", ...
                'Target',"selected",'TargetPeriapsisAltitude',NaN,'Steps',struct([]));
        end
        function value=conditionTemplate()
            value=struct('Kind',"",'Body',"target",'Op',"eq",'Value',true,'HoldSeconds',0);
        end
        function value=required(object,name)
            msp.MissionDefinition.object(object,'数据对象');
            if ~isfield(object,name), error('msp:InvalidMissionDefinition','缺少字段 %s。',name); end
            value=object.(name);
        end
        function object(value,label)
            if ~isstruct(value) || ~isscalar(value)
                error('msp:InvalidMissionDefinition','%s 必须为单个对象。',label);
            end
        end
        function values=objects(value,label,maximum)
            if isstruct(value)
                values=num2cell(value(:)');
            elseif iscell(value)
                values=value(:)';
            else
                error('msp:InvalidMissionDefinition','%s 必须为对象数组。',label);
            end
            if isempty(values) || numel(values)>maximum
                error('msp:InvalidMissionDefinition','%s 数量须在 1 至 %d 之间。',label,maximum);
            end
            for k=1:numel(values), msp.MissionDefinition.object(values{k},label); end
        end
        function value=number(value,label,minimum)
            if ~isnumeric(value) || ~isreal(value) || ~isscalar(value) || ~isfinite(value) || value<minimum
                error('msp:InvalidMissionDefinition','%s 必须为有效的有限数值。',label);
            end
            value=double(value);
        end
        function value=text(value,label,emptyAllowed)
            if nargin<3, emptyAllowed=false; end
            if ~(ischar(value) && (isrow(value) || isempty(value))) && ~(isstring(value) && isscalar(value))
                error('msp:InvalidMissionDefinition','%s 必须为文本。',label);
            end
            value=string(value);
            if ismissing(value) || (~emptyAllowed && strlength(value)==0)
                error('msp:InvalidMissionDefinition','%s 不能为空。',label);
            end
        end
        function value=identifier(value,label)
            value=msp.MissionDefinition.text(value,label);
            if isempty(regexp(char(value),'^[A-Za-z][A-Za-z0-9_-]*$','once'))
                error('msp:InvalidMissionDefinition','%s 必须是稳定的字母数字 ID。',label);
            end
        end
        function result=textList(value,label)
            if isempty(value), result=strings(1,0); return; end
            if ischar(value), value={value}; end
            if ~(iscell(value) || isstring(value)) || ~isvector(value)
                error('msp:InvalidMissionDefinition','%s 必须为文本数组。',label);
            end
            result=strings(1,numel(value));
            for k=1:numel(value)
                if iscell(value), item=value{k}; else, item=value(k); end
                result(k)=msp.MissionDefinition.text(item,label);
            end
            if numel(unique(result))~=numel(result), error('msp:InvalidMissionDefinition','%s 不能重复。',label); end
        end
    end
end
