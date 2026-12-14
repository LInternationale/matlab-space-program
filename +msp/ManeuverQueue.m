classdef ManeuverQueue < handle
    %MANEUVERQUEUE Transactional, sequential plans with explicit execution.
    % Planning impulses only change hypothetical snapshots. The private
    % execution guide counts actual engine impulse for one active node.
    properties (SetAccess=private)
        Plans = {}
        SelectedIndex = 0
        ExecutionIndex = 0
    end
    properties (Dependent,SetAccess=private)
        Plan
        ExecutionPlan
        Baseline
        Dirty
    end
    properties (Access=private)
        Guide
        Sources = {}
        ActiveSource = []
        Drafts = false(1,0)
        ActiveUsesRemaining = false
        SelectedPreview = []
        SelectedPreviewIndex = 0
        EmptyDirty = false
    end
    methods
        function data=exportState(obj)
            data=struct('Version',1,'Plans',{obj.Plans},'Sources',{obj.Sources}, ...
                'SelectedIndex',obj.SelectedIndex,'ExecutionIndex',obj.ExecutionIndex, ...
                'Drafts',obj.Drafts,'ActiveSource',obj.ActiveSource,'Guide',obj.Guide.exportState(), ...
                'ActiveUsesRemaining',obj.ActiveUsesRemaining,'EmptyDirty',obj.EmptyDirty);
        end

        function importState(obj,data)
            fields={'Version','Plans','Sources','SelectedIndex','ExecutionIndex','Drafts', ...
                'ActiveSource','Guide','ActiveUsesRemaining','EmptyDirty'};
            if ~isstruct(data) || ~isscalar(data) || ~all(isfield(data,fields)) || ...
                    ~isequal(data.Version,1) || ~iscell(data.Plans) || ~iscell(data.Sources) || ...
                    numel(data.Sources)~=numel(data.Plans) || ~islogical(data.Drafts) || ...
                    numel(data.Drafts)~=numel(data.Plans) || ...
                    (~isempty(data.Plans) && (~isrow(data.Plans) || ~isrow(data.Sources) || ~isrow(data.Drafts)))
                error('msp:Checkpoint','机动队列存档无效。');
            end
            n=numel(data.Plans);
            for name=["SelectedIndex","ExecutionIndex"]
                value=data.(name);
                if ~isnumeric(value) || ~isreal(value) || ~isscalar(value) || ~isfinite(value)
                    error('msp:Checkpoint','机动队列索引无效。');
                end
            end
            indices=[data.SelectedIndex data.ExecutionIndex];
            if any(indices~=fix(indices)) || any(indices<0) || ...
                    data.SelectedIndex>n || data.ExecutionIndex>n+double(n>0) || ...
                    (n>0 && any(indices==0))
                error('msp:Checkpoint','机动队列索引无效。');
            end
            guide=msp.ManeuverGuidance(); guide.importState(data.Guide);
            epochs=zeros(1,n);
            for k=1:n
                test=data.Guide; test.Plan=data.Plans{k};
                validator=msp.ManeuverGuidance(); validator.importState(test);
                if isempty(validator.Plan), error('msp:Checkpoint','队列中包含空机动节点。'); end
                obj.validateSource(data.Sources{k},validator.Plan);
                epochs(k)=data.Plans{k}.Epoch;
            end
            if any(~isfinite(epochs)) || any(diff(epochs)<=0) || ...
                    ~islogical(data.ActiveUsesRemaining) || ~isscalar(data.ActiveUsesRemaining) || ...
                    ~islogical(data.EmptyDirty) || ~isscalar(data.EmptyDirty)
                error('msp:Checkpoint','机动队列次序无效。');
            end
            if n>0 && data.ExecutionIndex<=n
                if ~isequaln(data.Plans{data.ExecutionIndex},guide.Plan) || ...
                        ~isequaln(data.ActiveSource,data.Sources{data.ExecutionIndex}) || ...
                        ~isequal(guide.Baseline,data.ActiveSource.State.engineDeltaV(:)) || ...
                        guide.Dirty~=data.Drafts(data.ExecutionIndex)
                    error('msp:Checkpoint','执行节点与机动队列不一致。');
                end
            elseif ~isempty(guide.Plan) || ~isempty(data.ActiveSource)
                error('msp:Checkpoint','空执行队列不能含有活动机动。');
            end
            obj.Plans=data.Plans; obj.Sources=data.Sources; obj.Drafts=data.Drafts;
            obj.SelectedIndex=data.SelectedIndex; obj.ExecutionIndex=data.ExecutionIndex;
            obj.ActiveSource=data.ActiveSource; obj.Guide=guide;
            obj.ActiveUsesRemaining=data.ActiveUsesRemaining; obj.EmptyDirty=data.EmptyDirty;
            obj.SelectedPreview=[]; obj.SelectedPreviewIndex=0;
        end

        function obj=ManeuverQueue(legacy,snapshot)
            obj.Guide=msp.ManeuverGuidance();
            if nargin==0, return; end
            if nargin<2 || ~isa(legacy,'msp.ManeuverGuidance')
                error('msp:InvalidManeuver','迁移机动队列需要原引导对象和当前飞行快照。');
            end
            % Keep the exact live handle: rebuilding here would erase the
            % already-delivered impulse or silently change its frozen plan.
            obj.Guide=legacy;
            obj.EmptyDirty=legacy.Dirty;
            if isempty(legacy.Plan), return; end
            source=obj.legacySource(snapshot,legacy);
            obj.Plans={legacy.Plan}; obj.Sources={source}; obj.ActiveSource=source;
            obj.SelectedIndex=1; obj.ExecutionIndex=1; obj.Drafts=legacy.Dirty;
            obj.ActiveUsesRemaining=legacy.usesRemainingImpulse();
        end

        function plan=get.Plan(obj)
            plan=[];
            if obj.SelectedIndex>=1 && obj.SelectedIndex<=numel(obj.Plans)
                plan=obj.Plans{obj.SelectedIndex};
            end
        end

        function plan=get.ExecutionPlan(obj)
            plan=[];
            if obj.ExecutionIndex>=1 && obj.ExecutionIndex<=numel(obj.Plans)
                plan=obj.Plans{obj.ExecutionIndex};
            end
        end

        function baseline=get.Baseline(obj)
            baseline=obj.Guide.Baseline;
        end

        function dirty=get.Dirty(obj)
            dirty=obj.SelectedIndex>=1 && obj.SelectedIndex<=numel(obj.Drafts) && obj.Drafts(obj.SelectedIndex);
            if obj.SelectedIndex==0, dirty=obj.EmptyDirty; end
        end

        function clear(obj)
            obj.Plans={}; obj.Sources={}; obj.Drafts=false(1,0);
            obj.SelectedIndex=0; obj.ExecutionIndex=0;
            obj.Guide=msp.ManeuverGuidance(); obj.ActiveSource=[];
            obj.ActiveUsesRemaining=false;
            obj.SelectedPreview=[]; obj.SelectedPreviewIndex=0;
            obj.EmptyDirty=false;
        end

        function select(obj,index)
            obj.checkIndex(index);
            obj.SelectedIndex=index;
        end

        function markDraft(obj)
            if isempty(obj.Plan), obj.EmptyDirty=true; return; end
            obj.requireEditable(obj.SelectedIndex);
            obj.Drafts(obj.SelectedIndex)=true;
            if obj.SelectedIndex==obj.ExecutionIndex, obj.Guide.markDraft(); end
        end

        function build(obj,snapshot,delay,components)
            if ~isnumeric(delay) || ~isreal(delay) || ~isscalar(delay) || ~isfinite(delay)
                error('msp:InvalidManeuver','节点延迟须为有限数值。');
            end
            epoch=snapshot.State.t+delay;
            obj.checkEpoch(snapshot,epoch);
            if isempty(obj.Plans)
                obj.append(snapshot,epoch,components); return;
            end
            obj.requireEditable(obj.SelectedIndex);
            index=obj.SelectedIndex;
            obj.checkNeighbors(obj.Plans,index,epoch);
            drafts=obj.Plans; drafts{index}.Epoch=epoch; drafts{index}.Components=components;
            guide=obj.Guide; source=obj.ActiveSource;
            if index==obj.ExecutionIndex
                guide=msp.ManeuverGuidance(); guide.build(snapshot,delay,components); source=snapshot;
                drafts{index}=guide.Plan;
            end
            [plans,sources]=obj.rebuild(snapshot,drafts,obj.ExecutionIndex,guide,source);
            flags=obj.Drafts; flags(index)=false;
            obj.commit(plans,sources,flags,index,obj.ExecutionIndex,guide,source);
            if index==obj.ExecutionIndex, obj.ActiveUsesRemaining=false; end
        end

        function append(obj,snapshot,absoluteEpoch,components)
            obj.checkEpoch(snapshot,absoluteEpoch);
            if isempty(obj.Plans)
                guide=msp.ManeuverGuidance();
                guide.build(snapshot,absoluteEpoch-snapshot.State.t,components);
                obj.commit({guide.Plan},{snapshot},false,1,1,guide,snapshot);
                obj.ActiveUsesRemaining=false; return;
            end
            epochs=cellfun(@(plan)plan.Epoch,obj.Plans);
            if any(abs(epochs-absoluteEpoch)<=1e-8)
                error('msp:InvalidManeuver','两个机动节点不能具有相同的时刻。');
            end
            index=find(epochs>absoluteEpoch,1);
            if isempty(index), index=numel(obj.Plans)+1; end
            if index<obj.ExecutionIndex
                error('msp:PlanUnavailable','不能在已执行的节点之前插入机动。');
            end
            guide=obj.Guide; source=obj.ActiveSource; execution=obj.ExecutionIndex;
            if execution>numel(obj.Plans)
                execution=index;
            elseif index==execution
                vm=guide.describe(snapshot);
                if norm(obj.counter(snapshot)-guide.Baseline)>1e-8 && vm.Phase~="complete"
                    error('msp:PlanUnavailable','当前节点已开始燃烧；请完成或删除该节点后再插入更早的机动。');
                end
            end
            item=struct('Epoch',absoluteEpoch,'Components',components);
            drafts=[obj.Plans(1:index-1),{item},obj.Plans(index:end)];
            flags=[obj.Drafts(1:index-1),false,obj.Drafts(index:end)];
            if index==execution
                guide=msp.ManeuverGuidance();
                guide.build(snapshot,absoluteEpoch-snapshot.State.t,components); source=snapshot;
                drafts{execution}=guide.Plan;
            end
            [plans,sources]=obj.rebuild(snapshot,drafts,execution,guide,source);
            obj.commit(plans,sources,flags,index,execution,guide,source);
            if index==execution, obj.ActiveUsesRemaining=false; end
        end

        function retime(obj,snapshot,absoluteEpoch)
            if isempty(obj.Plan), error('msp:PlanUnavailable','请先建立机动节点。'); end
            obj.requireEditable(obj.SelectedIndex);
            obj.checkEpoch(snapshot,absoluteEpoch);
            obj.checkNeighbors(obj.Plans,obj.SelectedIndex,absoluteEpoch);
            components=obj.Plan.Components; preserve=false;
            if obj.SelectedIndex==obj.ExecutionIndex
                preserve=obj.ActiveUsesRemaining || norm(obj.counter(snapshot)-obj.Guide.Baseline)>1e-10;
                if preserve
                    vm=obj.Guide.describe(snapshot);
                    reference=msp.ManeuverPlanner.create(snapshot,absoluteEpoch-snapshot.State.t,zeros(3,1));
                    components=reference.Basis'*vm.RemainingVector;
                end
            end
            obj.build(snapshot,absoluteEpoch-snapshot.State.t,components);
            if obj.SelectedIndex==obj.ExecutionIndex, obj.ActiveUsesRemaining=preserve; end
        end

        function rebaseRemaining(obj,snapshot)
            if isempty(obj.Plan), return; end
            obj.requireEditable(obj.SelectedIndex);
            if obj.SelectedIndex~=obj.ExecutionIndex, return; end
            if obj.Plan.Epoch<snapshot.State.t
                error('msp:PlanUnavailable','节点时刻已过，请重新计算未来节点。');
            end
            vm=obj.Guide.describe(snapshot);
            preserve=obj.ActiveUsesRemaining || norm(obj.counter(snapshot)-obj.Guide.Baseline)>1e-10;
            reference=msp.ManeuverPlanner.create(snapshot,obj.Plan.Epoch-snapshot.State.t,zeros(3,1));
            obj.build(snapshot,obj.Plan.Epoch-snapshot.State.t,reference.Basis'*vm.RemainingVector);
            obj.ActiveUsesRemaining=preserve;
        end

        function remove(obj,snapshot,index)
            if nargin<3, index=obj.SelectedIndex; end
            obj.requireEditable(index);
            drafts=obj.Plans; drafts(index)=[];
            flags=obj.Drafts; flags(index)=[];
            if isempty(drafts), obj.clear(); return; end
            execution=obj.ExecutionIndex; guide=obj.Guide; source=obj.ActiveSource;
            if index==execution
                guide=msp.ManeuverGuidance(); source=[];
                if execution<=numel(drafts)
                    obj.checkEpoch(snapshot,drafts{execution}.Epoch);
                    guide.build(snapshot,drafts{execution}.Epoch-snapshot.State.t,drafts{execution}.Components);
                    source=snapshot; drafts{execution}=guide.Plan; flags(execution)=false;
                end
            end
            [plans,sources]=obj.rebuild(snapshot,drafts,execution,guide,source);
            selected=min(index,numel(plans));
            obj.commit(plans,sources,flags,selected,execution,guide,source);
            if index==execution, obj.ActiveUsesRemaining=false; end
        end

        function advance(obj,snapshot)
            if isempty(obj.ExecutionPlan) || obj.ExecutionIndex>=numel(obj.Plans)
                error('msp:PlanUnavailable','队列中没有下一个待执行节点。');
            end
            vm=obj.Guide.describe(snapshot);
            if vm.Phase~="complete"
                error('msp:PlanUnavailable','当前机动尚未完成；完成后再启用下一节点。');
            end
            execution=obj.ExecutionIndex+1; drafts=obj.Plans;
            if obj.Drafts(execution)
                error('msp:PlanUnavailable','下一节点有未应用的修改，请先重新计算。');
            end
            obj.checkEpoch(snapshot,drafts{execution}.Epoch);
            guide=msp.ManeuverGuidance();
            guide.build(snapshot,drafts{execution}.Epoch-snapshot.State.t,drafts{execution}.Components);
            drafts{execution}=guide.Plan;
            [plans,sources]=obj.rebuild(snapshot,drafts,execution,guide,snapshot);
            flags=obj.Drafts; flags(execution)=false;
            obj.commit(plans,sources,flags,execution,execution,guide,snapshot);
            obj.ActiveUsesRemaining=false;
        end

        function vm=describe(obj,snapshot)
            vm=obj.Guide.describe(snapshot);
            vm.ExecutionIndex=obj.ExecutionIndex;
            vm.SelectedIndex=obj.SelectedIndex;
            vm.QueueCount=numel(obj.Plans);
        end

        function vm=describeSelected(obj,snapshot)
            if isempty(obj.Plan) || obj.SelectedIndex==obj.ExecutionIndex
                vm=obj.describe(snapshot); return;
            end
            index=obj.SelectedIndex; plan=obj.Plan;
            source=obj.Sources{index};
            if isempty(obj.SelectedPreview) || obj.SelectedPreviewIndex~=index
                preview=msp.ManeuverGuidance();
                preview.build(source,plan.Epoch-source.State.t,plan.Components);
                obj.SelectedPreview=preview; obj.SelectedPreviewIndex=index;
            end
            vm=obj.SelectedPreview.describe(source);
            vm.TimeToNode=plan.Epoch-snapshot.State.t;
            vm.CanAlign=false; vm.TargetDirection=[];
            vm.ExecutionIndex=obj.ExecutionIndex; vm.SelectedIndex=index; vm.QueueCount=numel(obj.Plans);
            if index<obj.ExecutionIndex
                vm.Phase="complete"; vm.Status="此节点已执行。";
                vm.RemainingDV=0; vm.RemainingVector=zeros(3,1); vm.BurnSeconds=0;
                vm.DeliveredDV=plan.DeltaVRequired;
            elseif obj.Drafts(index)
                vm.Phase="draft"; vm.Status="参数已修改；重新计算后更新此节点及后续轨迹。";
            else
                vm.Phase="queued"; vm.Status="待执行节点；完成当前机动后，手动启用下一节点。";
            end
        end

        function vm=queueView(obj,snapshot)
            count=numel(obj.Plans); labels=strings(1,count);
            for k=1:count
                state="待执行";
                if k<obj.ExecutionIndex, state="已完成";
                elseif k==obj.ExecutionIndex, state="当前执行"; end
                plan=obj.Plans{k};
                labels(k)=string(sprintf('%02d · %s · T%+.1f s · %.1f m/s', ...
                    k,state,plan.Epoch-snapshot.State.t,plan.DeltaVRequired));
            end
            current=obj.describe(snapshot);
            editable=obj.SelectedIndex>=obj.ExecutionIndex && obj.SelectedIndex>=1 && obj.SelectedIndex<=count;
            canAdvance=current.Phase=="complete" && obj.ExecutionIndex<count;
            if canAdvance
                canAdvance=obj.Plans{obj.ExecutionIndex+1}.Epoch>=snapshot.State.t && ~obj.Drafts(obj.ExecutionIndex+1);
            end
            vm=struct('Nodes',labels,'SelectedIndex',obj.SelectedIndex,'ExecutionIndex',obj.ExecutionIndex, ...
                'CanAdvance',canAdvance,'CanEditSelected',editable,'CanDeleteSelected',editable);
        end

        function plans=snapshotPlans(obj,snapshot)
            plans={};
            if isempty(obj.ExecutionPlan), return; end
            vm=obj.Guide.describe(snapshot);
            if ismember(vm.Phase,["invalid","draft","empty"]), return; end
            active=obj.ExecutionIndex; first=obj.Plans{active};
            delivered=norm(obj.counter(snapshot)-obj.Guide.Baseline);
            if first.Epoch<snapshot.State.t && delivered<=1e-10 && vm.Phase~="complete", return; end
            % A completed burn is already part of the actual state. Keep its
            % UI record until explicit advance, but do not replay it in a
            % prediction. Future zero-cost planning anchors remain pickable.
            completed=vm.Phase=="complete" && (first.Epoch<=snapshot.State.t || delivered>1e-10);
            for k=active:numel(obj.Plans)
                if k==active && completed, continue; end
                plan=obj.Plans{k};
                plan.QueueIndex=k; plan.OriginalEpoch=plan.Epoch; plan.EffectiveEpoch=plan.Epoch;
                if k==active
                    plan.DeltaVelocity=vm.RemainingVector;
                    plan.DeltaVRequired=norm(vm.RemainingVector);
                    plan.EffectiveEpoch=max(plan.Epoch,snapshot.State.t);
                elseif plan.Epoch<=snapshot.State.t
                    plans={}; return;
                end
                plans{end+1}=plan; %#ok<AGROW>
            end
        end
    end
    methods (Static)
        function queue=fromGuidance(legacy,snapshot)
            if isa(legacy,'msp.ManeuverQueue'), queue=legacy; return; end
            queue=msp.ManeuverQueue(legacy,snapshot);
        end
    end
    methods (Access=private)
        function [plans,sources]=rebuild(obj,snapshot,drafts,execution,guide,activeSource)
            plans=drafts; sources=cell(size(drafts));
            for k=1:min(execution-1,numel(drafts))
                sources{k}=obj.Sources{k};
            end
            if execution>numel(drafts), return; end
            vm=guide.describe(snapshot);
            if vm.Phase=="invalid"
                error('msp:PlanUnavailable','%s',vm.Status);
            end
            active=guide.Plan; plans{execution}=active; sources{execution}=activeSource;
            effective=active.Epoch;
            if effective<snapshot.State.t
                if norm(obj.counter(snapshot)-guide.Baseline)<=1e-10 && vm.Phase~="complete"
                    error('msp:PlanUnavailable','当前节点时刻已过，请先重新规划当前节点。');
                end
                effective=snapshot.State.t;
            end
            coast=msp.ManeuverPlanner.create(snapshot,effective-snapshot.State.t,zeros(3,1));
            current=obj.afterImpulse(snapshot,coast,vm.RemainingVector);
            for k=execution+1:numel(drafts)
                if drafts{k}.Epoch<=current.State.t+1e-8
                    error('msp:InvalidManeuver','后续节点必须晚于前一个节点和当前执行时刻。');
                end
                source=current;
                plan=msp.ManeuverPlanner.create(source,drafts{k}.Epoch-source.State.t,drafts{k}.Components);
                plans{k}=plan; sources{k}=source;
                current=obj.afterImpulse(source,plan,plan.DeltaVelocity);
            end
        end

        function commit(obj,plans,sources,flags,selected,execution,guide,activeSource)
            obj.Plans=plans; obj.Sources=sources; obj.Drafts=flags;
            obj.SelectedIndex=selected; obj.ExecutionIndex=execution;
            obj.Guide=guide; obj.ActiveSource=activeSource;
            obj.SelectedPreview=[]; obj.SelectedPreviewIndex=0;
            obj.EmptyDirty=false;
        end

        function requireEditable(obj,index)
            obj.checkIndex(index);
            if index<obj.ExecutionIndex
                error('msp:PlanUnavailable','已执行节点仅供查看；请选择待执行节点。');
            end
        end

        function checkIndex(obj,index)
            if ~isnumeric(index) || ~isreal(index) || ~isscalar(index) || ...
                    ~isfinite(index) || fix(index)~=index || index<1 || index>numel(obj.Plans)
                error('msp:InvalidManeuver','请选择队列中的有效节点。');
            end
        end
    end
    methods (Static,Access=private)
        function validateSource(source,plan)
            % A later source is a hypothetical post-impulse snapshot; it is
            % validated independently, never applied to the live spacecraft.
            fields={'World','Craft','State','Telemetry'};
            if ~isstruct(source) || ~isscalar(source) || ~all(isfield(source,fields)) || ...
                    ~isstruct(source.Telemetry) || ~isscalar(source.Telemetry) || ...
                    ~isfield(source.Telemetry,'thrust') || ...
                    ~isnumeric(source.Telemetry.thrust) || ~isreal(source.Telemetry.thrust) || ...
                    ~isscalar(source.Telemetry.thrust) || ~isfinite(source.Telemetry.thrust) || source.Telemetry.thrust<0
                error('msp:Checkpoint','机动节点源飞行状态不完整。');
            end
            try
                validator=msp.Simulation(); validator.importState(source);
            catch exception
                error('msp:Checkpoint','机动节点源飞行状态无效：%s',exception.message);
            end
            s=source.State;
            if ~all(isfield(s,{'engineDeltaV','phase','stage','t','r','v'})) || ...
                    ~isnumeric(s.engineDeltaV) || ~isreal(s.engineDeltaV) || ...
                    ~isequal(size(s.engineDeltaV),[3 1]) || any(~isfinite(s.engineDeltaV)) || ...
                    string(s.phase)~="flight" || s.stage~=plan.SourceStage || s.t~=plan.SourceEpoch || ...
                    ~isequal(s.r,plan.SourcePosition) || ~isequal(s.v,plan.SourceVelocity)
                error('msp:Checkpoint','机动节点与源飞行状态不一致。');
            end
            ids=msp.ReferenceFrame.homeId(source.World);
            if isfield(source.World,'System'), ids=string({source.World.System.Bodies.Id}); end
            if ~ismember(string(plan.ReferenceBodyId),ids)
                error('msp:Checkpoint','机动节点参考天体不存在。');
            end
        end

        function source=legacySource(snapshot,legacy)
            % Source kinematics and active-stage propellant were stored in
            % legacy plans. No reconstructed field is applied to the flight.
            source=snapshot; plan=legacy.Plan;
            source.State.t=plan.SourceEpoch; source.State.r=plan.SourcePosition;
            source.State.v=plan.SourceVelocity; source.State.stage=plan.SourceStage;
            source.State.phase="flight"; source.State.engineDeltaV=legacy.Baseline;
            source.State.referenceBodyId=msp.ReferenceFrame.homeId(snapshot.World);
            source.State.throttle=0;
            if isfield(source,'Telemetry'), source.Telemetry.thrust=0; end
            if plan.SourceStage<=2 && isfield(plan,'FuelAvailable')
                stage=plan.SourceStage; source.State.fuel(stage)=plan.FuelAvailable;
                if isfield(plan,'FuelRequired') && plan.DeltaVRequired>1e-8 && plan.FuelRequired>0
                    c=source.Craft; impulses=[c.Isp1 c.Isp2];
                    mass=plan.FuelRequired/(-expm1(-plan.DeltaVRequired/(9.80665*impulses(stage))));
                    fixed=c.PayloadMass+c.Dry2+source.State.fuel(2)+msp.PayloadFairing.mass(c,source.State);
                    if stage==1, fixed=fixed+c.Dry1+source.State.fuel(1); end
                    recovered=mass-fixed;
                    if isfield(source.State,'rcsFuel') && recovered>=-1e-7 && recovered<=c.RCSFuel+1e-7
                        source.State.rcsFuel=max(0,recovered);
                    end
                end
            end
        end

        function checkEpoch(snapshot,epoch)
            if ~isnumeric(epoch) || ~isreal(epoch) || ~isscalar(epoch) || ~isfinite(epoch) || ...
                    epoch<snapshot.State.t || epoch-snapshot.State.t>msp.ManeuverPlanner.MaximumDelay
                error('msp:InvalidManeuver','节点时刻须位于当前时刻之后的规划范围内。');
            end
        end

        function checkNeighbors(plans,index,epoch)
            if (index>1 && epoch<=plans{index-1}.Epoch+1e-8) || ...
                    (index<numel(plans) && epoch>=plans{index+1}.Epoch-1e-8)
                error('msp:InvalidManeuver','拖动节点不能越过相邻节点；请在对应轨迹段新增节点。');
            end
        end

        function current=afterImpulse(source,plan,delta)
            current=source; current.State.t=plan.Epoch;
            current.State.r=plan.Position; current.State.v=plan.PreVelocity+delta;
            current.State.referenceBodyId=plan.ReferenceBodyId;
            current.State.throttle=0;
            if isfield(current,'Telemetry'), current.Telemetry.thrust=0; end
            % Propellant bookkeeping affects later planning budgets only.
            % The real spacecraft and integrated engine counter are untouched.
            stage=current.State.stage;
            if stage<=2
                c=current.Craft; s=current.State;
                mass=c.PayloadMass+c.Dry2+s.fuel(2)+msp.PayloadFairing.mass(c,s);
                if isfield(s,'rcsFuel'), mass=mass+s.rcsFuel; end
                if stage==1, mass=mass+c.Dry1+s.fuel(1); end
                impulses=[c.Isp1 c.Isp2]; exhaust=9.80665*impulses(stage);
                consumed=-mass*expm1(-norm(delta)/exhaust);
                current.State.fuel(stage)=max(0,s.fuel(stage)-consumed);
            end
        end

        function value=counter(snapshot)
            value=zeros(3,1);
            if isfield(snapshot.State,'engineDeltaV'), value=snapshot.State.engineDeltaV; end
            value=value(:);
        end
    end
end
