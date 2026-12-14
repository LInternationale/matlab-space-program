classdef MissionTracker < handle
    %MISSIONTRACKER Observe real snapshots and latch dependency milestones.
    % The tracker never advances time, creates burns, or writes flight state.
    properties (SetAccess=private)
        Pack
        SelectedId = ""
        TargetId = ""
        StartedAt = NaN
        LastTime = NaN
        Completed = false
        Failed = false
        Reason = ""
    end
    properties (Access=private)
        Definition = []
        CompletedAt = zeros(1,0)
        ConditionSince = {}
        Observations = struct('Id',{},'Inside',{},'Entered',{},'Exited',{})
    end

    methods
        function obj=MissionTracker(pack)
            required={'SchemaVersion','Missions','HomeBodyId','BodyIds','BodyNames'};
            if ~isstruct(pack) || ~isscalar(pack) || ~all(isfield(pack,required)) || pack.SchemaVersion~=1
                error('msp:InvalidMissionDefinition','请先加载经过校验的任务包。');
            end
            obj.Pack=pack;
        end

        function clear(obj)
            obj.SelectedId=""; obj.TargetId=""; obj.Definition=[];
            obj.StartedAt=NaN; obj.LastTime=NaN; obj.Completed=false; obj.Failed=false; obj.Reason="";
            obj.CompletedAt=zeros(1,0); obj.ConditionSince={};
            obj.Observations=struct('Id',{},'Inside',{},'Entered',{},'Exited',{});
        end

        function select(obj,id,targetId,snapshot)
            id=msp.MissionTracker.text(id,true);
            if strlength(id)==0, obj.clear(); return; end
            pack=msp.MissionDefinition.validate(obj.Pack,snapshot.World);
            index=find(string({pack.Missions.Id})==id,1);
            if isempty(index), error('msp:InvalidMissionSelection','任务不存在：%s',id); end
            mission=pack.Missions(index);
            if mission.Target=="home"
                target=pack.HomeBodyId;
            elseif mission.Target=="selected"
                target=msp.MissionTracker.text(targetId,false);
            else
                target=mission.Target;
            end
            if ~ismember(target,pack.BodyIds)
                error('msp:InvalidMissionSelection','任务目标不在当前世界中：%s',target);
            end
            msp.MissionTracker.validateSnapshot(snapshot);
            % Candidate construction keeps a failed selection atomic.
            candidate=msp.MissionTracker(obj.Pack);
            candidate.SelectedId=id; candidate.TargetId=target; candidate.Definition=mission;
            candidate.StartedAt=snapshot.State.t;
            candidate.CompletedAt=nan(1,numel(mission.Steps));
            candidate.ConditionSince=arrayfun(@(step)nan(1,numel(step.Conditions)+numel(step.AnyConditions)), ...
                mission.Steps,'UniformOutput',false);
            candidate.update(snapshot);
            obj.copy(candidate);
        end

        function update(obj,snapshot)
            if obj.SelectedId=="" || obj.Completed || obj.Failed, return; end
            msp.MissionTracker.validateSnapshot(snapshot);
            now=snapshot.State.t;
            if isfinite(obj.LastTime) && now<obj.LastTime-1e-8
                error('msp:MissionTimeReversed','任务时间倒退；请随飞行存档一起恢复任务记录。');
            end
            if ~ismember(obj.TargetId,msp.MissionTracker.bodyIds(snapshot.World))
                error('msp:InvalidMissionSelection','当前世界已不包含任务目标。');
            end
            obj.observe(snapshot);
            obj.LastTime=now;
            if string(snapshot.State.phase)=="crashed"
                obj.Failed=true; obj.Reason="航天器坠毁，任务未完成。"; return;
            end
            steps=obj.Definition.Steps; ids=string({steps.Id});
            % Several milestones can be observed on the same physical frame.
            % This is especially useful when selecting an in-flight mission.
            for pass=1:numel(steps)
                changed=false;
                for k=1:numel(steps)
                    if isfinite(obj.CompletedAt(k)) || ...
                            ~all(ismember(steps(k).Requires,ids(isfinite(obj.CompletedAt))))
                        continue;
                    end
                    allCount=numel(steps(k).Conditions);
                    conditions=[steps(k).Conditions steps(k).AnyConditions];
                    satisfied=false(1,numel(conditions));
                    since=obj.ConditionSince{k};
                    for j=1:numel(conditions)
                        truth=obj.evaluate(snapshot,conditions(j));
                        if truth
                            if ~isfinite(since(j)), since(j)=now; end
                            truth=now-since(j)>=conditions(j).HoldSeconds-1e-8;
                        else
                            since(j)=NaN;
                        end
                        satisfied(j)=truth;
                    end
                    obj.ConditionSince{k}=since;
                    allSatisfied=all(satisfied(1:allCount));
                    anySatisfied=numel(conditions)==allCount || any(satisfied(allCount+1:end));
                    if allSatisfied && anySatisfied, obj.CompletedAt(k)=now; changed=true; end
                end
                if ~changed, break; end
            end
            obj.Completed=all(isfinite(obj.CompletedAt));
            if obj.Completed, obj.Reason="任务完成。"; end
        end

        function vm=describe(obj,snapshot)
            if nargin<2, snapshot=[]; end
            stepTemplate=struct('Id',"",'Name',"",'Description',"",'State',"",'CompletedAt',NaN);
            vm=struct('Id',obj.SelectedId,'SelectedId',obj.SelectedId,'Name',"自由飞行", ...
                'Description',"选择任务，或自由探索当前世界。",'Strategy',"manual", ...
                'TargetId',obj.TargetId,'TargetName',"",'TargetPeriapsisAltitude',NaN, ...
                'Status',"idle",'Steps',repmat(stepTemplate,1,0),'ActiveStep',[], ...
                'ActiveSteps',repmat(stepTemplate,1,0),'Completed',obj.Completed,'Failed',obj.Failed, ...
                'Reason',obj.Reason,'StartedAt',obj.StartedAt,'Elapsed',0,'Progress',0);
            if obj.SelectedId=="", return; end
            mission=obj.Definition;
            vm.Name=mission.Name; vm.Description=mission.Description; vm.Strategy=mission.Strategy;
            vm.TargetPeriapsisAltitude=mission.TargetPeriapsisAltitude;
            index=find(obj.Pack.BodyIds==obj.TargetId,1);
            if ~isempty(index), vm.TargetName=obj.Pack.BodyNames(index); end
            now=obj.LastTime;
            if ~isempty(snapshot), now=snapshot.State.t; end
            vm.Elapsed=max(0,now-obj.StartedAt);
            vm.Status="active";
            if obj.Completed, vm.Status="complete";
            elseif obj.Failed, vm.Status="failed"; end
            vm.Steps=repmat(stepTemplate,1,numel(mission.Steps));
            ids=string({mission.Steps.Id}); complete=isfinite(obj.CompletedAt);
            for k=1:numel(mission.Steps)
                step=mission.Steps(k); state="locked";
                if complete(k), state="complete";
                elseif ~obj.Failed && all(ismember(step.Requires,ids(complete))), state="active"; end
                vm.Steps(k)=struct('Id',step.Id,'Name',step.Name,'Description',step.Description, ...
                    'State',state,'CompletedAt',obj.CompletedAt(k));
            end
            vm.ActiveSteps=vm.Steps(string({vm.Steps.State})=="active");
            if ~isempty(vm.ActiveSteps), vm.ActiveStep=vm.ActiveSteps(1); end
            vm.Progress=sum(complete)/numel(complete);
        end

        function data=exportState(obj)
            data=struct('Version',1,'Pack',obj.Pack,'SelectedId',obj.SelectedId, ...
                'TargetId',obj.TargetId,'StartedAt',obj.StartedAt,'LastTime',obj.LastTime, ...
                'Completed',obj.Completed,'Failed',obj.Failed,'Reason',obj.Reason, ...
                'CompletedAt',obj.CompletedAt,'ConditionSince',{obj.ConditionSince}, ...
                'Observations',obj.Observations);
        end

        function importState(obj,data,snapshot)
            % Restore observed progress exactly, without re-evaluating history.
            required={'Version','Pack','SelectedId','TargetId','StartedAt','LastTime', ...
                'Completed','Failed','Reason','CompletedAt','ConditionSince','Observations'};
            if ~isstruct(data) || ~isscalar(data) || ~all(isfield(data,required)) || ~isequal(data.Version,1)
                error('msp:InvalidMissionState','无效的任务存档。');
            end
            msp.MissionTracker.validateSnapshot(snapshot);
            pack=msp.MissionDefinition.validate(data.Pack,snapshot.World);
            if isfield(data.Pack,'SourceFiles'), pack.SourceFiles=data.Pack.SourceFiles; end
            candidate=msp.MissionTracker(pack);
            candidate.SelectedId=msp.MissionTracker.text(data.SelectedId,true);
            if candidate.SelectedId==""
                if data.Completed || data.Failed || ~isempty(data.CompletedAt) || ...
                        ~isempty(data.ConditionSince) || ~isempty(data.Observations)
                    error('msp:InvalidMissionState','空任务存档不能包含进度。');
                end
                obj.copy(candidate); return;
            end
            index=find(string({pack.Missions.Id})==candidate.SelectedId,1);
            if isempty(index), error('msp:InvalidMissionState','存档引用了不存在的任务。'); end
            candidate.Definition=pack.Missions(index);
            candidate.TargetId=msp.MissionTracker.text(data.TargetId,false);
            if ~ismember(candidate.TargetId,pack.BodyIds) || ...
                    (candidate.Definition.Target=="home" && candidate.TargetId~=pack.HomeBodyId) || ...
                    (~ismember(candidate.Definition.Target,["home","selected"]) && candidate.TargetId~=candidate.Definition.Target)
                error('msp:InvalidMissionState','存档任务目标与定义不一致。');
            end
            times=[data.StartedAt data.LastTime];
            if ~isnumeric(times) || ~isreal(times) || numel(times)~=2 || any(~isfinite(times)) || ...
                    times(1)<0 || times(2)<times(1) || times(2)>snapshot.State.t+1e-8
                error('msp:InvalidMissionState','任务存档的观察时刻无效。');
            end
            candidate.StartedAt=times(1); candidate.LastTime=times(2);
            count=numel(candidate.Definition.Steps);
            done=data.CompletedAt;
            if ~isnumeric(done) || ~isreal(done) || ~isvector(done) || numel(done)~=count || ...
                    any(~isnan(done(:)) & (~isfinite(done(:)) | done(:)<times(1) | done(:)>times(2)))
                error('msp:InvalidMissionState','任务步骤完成时刻无效。');
            end
            candidate.CompletedAt=reshape(done,1,[]);
            if ~islogical(data.Completed) || ~isscalar(data.Completed) || ...
                    ~islogical(data.Failed) || ~isscalar(data.Failed) || ...
                    (data.Completed && data.Failed) || data.Completed~=all(isfinite(done))
                error('msp:InvalidMissionState','任务完成标记与步骤记录不一致。');
            end
            candidate.Completed=data.Completed; candidate.Failed=data.Failed;
            candidate.Reason=msp.MissionTracker.text(data.Reason,true);
            if ~iscell(data.ConditionSince) || numel(data.ConditionSince)~=count
                error('msp:InvalidMissionState','任务持续条件记录无效。');
            end
            candidate.ConditionSince=reshape(data.ConditionSince,1,[]);
            ids=string({candidate.Definition.Steps.Id});
            for k=1:count
                step=candidate.Definition.Steps(k); since=candidate.ConditionSince{k};
                if ~isnumeric(since) || ~isreal(since) || ~isvector(since) || ...
                        numel(since)~=numel(step.Conditions)+numel(step.AnyConditions) || ...
                        any(~isnan(since(:)) & (~isfinite(since(:)) | since(:)<times(1) | since(:)>times(2)))
                    error('msp:InvalidMissionState','任务条件开始时刻无效。');
                end
                if isfinite(done(k))
                    [~,dependencies]=ismember(step.Requires,ids);
                    if any(~isfinite(done(dependencies))) || any(done(dependencies)>done(k))
                        error('msp:InvalidMissionState','任务完成记录违反步骤依赖。');
                    end
                end
            end
            observations=data.Observations;
            if ~isstruct(observations) || numel(observations)~=numel(pack.BodyIds) || ...
                    ~all(isfield(observations,{'Id','Inside','Entered','Exited'})) || ...
                    ~isequal(string({observations.Id}),pack.BodyIds)
                error('msp:InvalidMissionState','任务天体事件记录无效。');
            end
            for k=1:numel(observations)
                for field=["Inside","Entered","Exited"]
                    value=observations(k).(field);
                    if ~islogical(value) || ~isscalar(value)
                        error('msp:InvalidMissionState','任务事件必须使用布尔标记。');
                    end
                end
                if observations(k).Exited && ~observations(k).Entered
                    error('msp:InvalidMissionState','尚未进入 SOI，不能记录已经离开。');
                end
            end
            candidate.Observations=reshape(observations,1,[]);
            obj.copy(candidate);
        end
    end

    methods (Access=private)
        function observe(obj,snapshot)
            state=snapshot.State;
            if isfield(snapshot,'Celestial')
                regions=msp.ReferenceFrame.regions(snapshot.World,state.t,snapshot.Celestial);
            else
                regions=msp.ReferenceFrame.regions(snapshot.World,state.t);
            end
            if isempty(obj.Observations)
                template=struct('Id',"",'Inside',false,'Entered',false,'Exited',false);
                obj.Observations=repmat(template,1,numel(regions));
                for k=1:numel(regions), obj.Observations(k).Id=regions(k).Id; end
            end
            for k=1:numel(regions)
                inside=norm(state.r(:)-regions(k).Center)<=regions(k).Radius;
                previous=obj.Observations(k).Inside;
                obj.Observations(k).Inside=inside;
                obj.Observations(k).Entered=obj.Observations(k).Entered || inside;
                obj.Observations(k).Exited=obj.Observations(k).Exited || (previous && ~inside);
            end
        end

        function truth=evaluate(obj,snapshot,condition)
            s=snapshot.State; body=obj.resolve(condition.Body); value=NaN;
            kind=condition.Kind;
            switch kind
                case 'launched', value=logical(s.launched);
                case 'phase', value=string(s.phase);
                case 'reference', value=string(s.referenceBodyId);
                case 'elapsed', value=s.t-obj.StartedAt;
                case 'fuel', value=sum(s.fuel);
                case 'chute', value=logical(s.chute);
                case 'landed'
                    value=string(s.phase)=="landed" && isfield(s,'contactBodyId') && string(s.contactBodyId)==body;
                case {'entered_soi','exited_soi'}
                    index=find(string({obj.Observations.Id})==body,1);
                    value=false;
                    if ~isempty(index)
                        if kind=="entered_soi", value=obj.Observations(index).Entered;
                        else, value=obj.Observations(index).Exited; end
                    end
                otherwise
                    ref=msp.ReferenceFrame.describe(snapshot.World,s.t,s.r,s.v,body);
                    radius=norm(ref.Position); relative=s.v(:)-ref.AirVelocity;
                    vertical=dot(relative,ref.Position)/radius;
                    flying=string(s.phase)=="flight"; inside=radius<=ref.SOIRadius;
                    switch kind
                        case 'altitude', value=radius-ref.World.Radius;
                        case 'surface_speed', value=norm(relative);
                        case 'vertical_speed', value=vertical;
                        case 'horizontal_speed', value=norm(relative-vertical*ref.Position/radius);
                        case 'descending', value=flying && inside && vertical < -1;
                        case 'outbound', value=flying && inside && vertical > 1;
                        case {'outside_atmosphere','space_reached'}
                            threshold=ref.World.AtmosphereHeight+100;
                            value=flying && radius-ref.World.Radius>threshold;
                            if kind=="space_reached" && body==obj.Pack.HomeBodyId && ...
                                    s.launched && isfield(s,'maxAltitude')
                                value=value || s.maxAltitude>threshold;
                            end
                        otherwise
                            elements=msp.ManeuverPlanner.elements(ref.Position,ref.Velocity,ref.World.Mu,ref.World.Radius);
                            margin=max(100,.004*ref.World.Radius);
                            clearPeriapsis=elements.Periapsis>ref.World.AtmosphereHeight+margin;
                            bound=flying && inside && isfinite(elements.Apoapsis);
                            if kind=="periapsis", value=elements.Periapsis;
                            elseif kind=="apoapsis", value=elements.Apoapsis;
                            elseif kind=="orbit"
                                value=bound && clearPeriapsis;
                            elseif kind=="bound_orbit", value=bound;
                            elseif kind=="periapsis_clear", value=flying && inside && clearPeriapsis;
                            elseif kind=="orbit_recorded"
                                value=bound && clearPeriapsis;
                                if body==obj.Pack.HomeBodyId && isfield(s,'orbitAchieved')
                                    value=value || logical(s.orbitAchieved);
                                end
                            elseif kind=="return_trajectory"
                                value=flying && inside && ...
                                    elements.Periapsis<max(1000,ref.World.AtmosphereHeight);
                            end
                    end
            end
            expected=condition.Value;
            if kind=="reference", expected=obj.resolve(expected); end
            switch condition.Op
                case 'eq', truth=value==expected;
                case 'ne', truth=value~=expected;
                case 'lt', truth=value<expected;
                case 'le', truth=value<=expected;
                case 'gt', truth=value>expected;
                case 'ge', truth=value>=expected;
            end
            truth=logical(truth);
        end

        function id=resolve(obj,id)
            id=string(id);
            if id=="home", id=obj.Pack.HomeBodyId;
            elseif id=="target", id=obj.TargetId; end
        end

        function copy(obj,other)
            fields={'Pack','SelectedId','TargetId','StartedAt','LastTime','Completed','Failed','Reason', ...
                'Definition','CompletedAt','ConditionSince','Observations'};
            for k=1:numel(fields), obj.(fields{k})=other.(fields{k}); end
        end
    end

    methods (Static,Access=private)
        function ids=bodyIds(world)
            ids=msp.ReferenceFrame.homeId(world);
            if isfield(world,'System'), ids=string({world.System.Bodies.Id}); end
        end
        function value=text(value,emptyAllowed)
            if ~(ischar(value) && (isrow(value) || isempty(value))) && ~(isstring(value) && isscalar(value))
                error('msp:InvalidMissionSelection','任务及天体 ID 必须为文本。');
            end
            value=string(value);
            if ismissing(value) || (~emptyAllowed && strlength(value)==0)
                error('msp:InvalidMissionSelection','任务及天体 ID 不能为空。');
            end
        end
        function validateSnapshot(snapshot)
            if ~isstruct(snapshot) || ~isscalar(snapshot) || ~all(isfield(snapshot,{'State','World'})) || ...
                    ~isstruct(snapshot.State) || ~isscalar(snapshot.State) || ~isfield(snapshot.State,'t') || ...
                    ~isnumeric(snapshot.State.t) || ~isreal(snapshot.State.t) || ~isscalar(snapshot.State.t) || ...
                    ~isfinite(snapshot.State.t) || snapshot.State.t<0
                error('msp:InvalidMissionState','任务观察需要有效的飞行快照。');
            end
        end
    end
end
