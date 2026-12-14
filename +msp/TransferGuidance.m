classdef TransferGuidance < handle
    %TRANSFERGUIDANCE Read-only transfer candidates and encounter freshness.
    % Applying a returned node, throttle and stage controls belong to the
    % session. Stored predictions are never allowed to move the spacecraft.
    properties (SetAccess=private)
        Result = []
        Encounter = []
        Status = ""
        Kind = ""
        Inputs = []
    end
    properties (Access=private)
        SnapshotSignature = []
        LivePlanSignature = []
    end

    methods
        function result=search(obj,snapshot,settings,livePlan)
            if nargin<4, livePlan=[]; end
            inputs=obj.inputs(settings);
            [canSearch,~,reason]=obj.availability(snapshot,inputs);
            if ~canSearch, error('msp:TransferUnavailable','%s',reason); end
            result=msp.TransferPlanner.generate(snapshot,inputs.TargetId,inputs.PeriapsisAltitude);
            obj.Result=result;
            obj.Encounter=result.Encounter;
            obj.Status=string(result.Status);
            obj.Kind="candidate";
            obj.remember(snapshot,inputs,livePlan);
        end

        function encounter=analyze(obj,snapshot,settings,livePlan)
            if nargin<4, livePlan=[]; end
            inputs=obj.inputs(settings);
            [~,canAnalyze,~,reason]=obj.availability(snapshot,inputs);
            if ~canAnalyze, error('msp:TransferUnavailable','%s',reason); end
            queued=iscell(livePlan) || (isstruct(livePlan) && numel(livePlan)>1);
            planCount=0;
            if queued && ~isempty(livePlan)
                plans=obj.futurePlans(snapshot,livePlan); planCount=numel(plans);
                route=msp.ManeuverRoute.build(snapshot,plans,[],struct('Horizon',21600));
                nodeEpoch=NaN;
                if ~isempty(route.Nodes), nodeEpoch=route.Nodes(1).Epoch; end
                metadata=struct('PlanApplied',route.CompletedNodes>0,'NodeEpoch',nodeEpoch, ...
                    'RequestedDuration',route.CombinedTrace.EndTime-snapshot.State.t);
                encounter=msp.EncounterPredictor.analyzeTrace(snapshot.World,snapshot.State.t, ...
                    route.CombinedTrace,inputs.TargetId,metadata);
                encounter.PlannedNodeCount=planCount;
            else
                plan=obj.futurePlan(snapshot,livePlan);
                duration=21600;
                if ~isempty(plan)
                    duration=min(7*86400,max(duration,plan.Epoch-snapshot.State.t+21600));
                    planCount=1;
                end
                encounter=msp.EncounterPredictor.analyze(snapshot,inputs.TargetId,plan,duration);
            end
            obj.Result=[];
            obj.Encounter=encounter;
            obj.Status=obj.encounterStatus(encounter);
            obj.Kind="coast";
            if encounter.PlanApplied, obj.Kind="node"; end
            if encounter.PlanApplied && planCount>1, obj.Kind="queue"; end
            obj.remember(snapshot,inputs,livePlan);
        end

        function reset(obj)
            obj.Result=[]; obj.Encounter=[]; obj.Status=""; obj.Kind="";
            obj.Inputs=[]; obj.SnapshotSignature=[]; obj.LivePlanSignature=[];
        end

        function vm=describe(obj,snapshot,settings,livePlan)
            if nargin<4, livePlan=[]; end
            inputs=obj.inputs(settings);
            [canSearch,canAnalyze,searchReason,analyzeReason]=obj.availability(snapshot,inputs);
            vm=struct('CanSearch',canSearch,'CanAnalyze',canAnalyze, ...
                'CanDepart',false,'CanCapture',false,'Busy',false,'Stale',false, ...
                'HasNode',~isempty(livePlan),'Status',"选择目标，搜索下一次出发机会。", ...
                'Hint',"建立节点后由你控制姿态和点火。", ...
                'HohmannTime',NaN,'HohmannDepartureDV',NaN,'HohmannArrivalDV',NaN, ...
                'DepartureIn',NaN,'DepartureDV',NaN,'FlightTime',NaN, ...
                'EncounterStatus',"尚未预测",'ClosestIn',NaN,'ClosestAltitude',NaN, ...
                'ClosestLabel',"最近接近高度", ...
                'RelativeSpeed',NaN,'CaptureDV',NaN,'CircularizationDV',NaN, ...
                'EncounterSource',"当前飞行");
            if ~canAnalyze
                vm.Status=analyzeReason;
            elseif ~canSearch
                vm.Status=searchReason;
            end
            if obj.Kind=="", return; end
            vm.Status=obj.Status;
            vm.Stale=~obj.fresh(snapshot,inputs,livePlan);
            if ~isempty(obj.Result)
                result=obj.Result;
                if isfield(result.Hohmann,'Time')
                    vm.HohmannTime=result.Hohmann.Time;
                    vm.HohmannDepartureDV=abs(result.Hohmann.DepartureDV);
                    vm.HohmannArrivalDV=abs(result.Hohmann.ArrivalDV);
                end
                vm.DepartureIn=result.DepartureEpoch-snapshot.State.t;
                vm.DepartureDV=result.DepartureDV;
                vm.FlightTime=result.TransferSeconds;
                vm.CanDepart=~vm.Stale && canSearch && obj.Kind=="candidate" && result.Success;
            end
            if obj.Kind=="candidate"
                vm.EncounterSource="拟定转移方案";
                vm.Hint="先建立出发节点；抵达目标影响范围后再预测捕获。";
            elseif obj.Kind=="node"
                vm.EncounterSource="当前机动节点";
                vm.Hint="执行机动后，重新预测当前飞行轨迹。";
            elseif obj.Kind=="queue"
                vm.EncounterSource="机动队列";
                vm.Hint="按队列顺序预测；实际点火时机与油门由你控制。";
            end
            if ~isempty(obj.Encounter)
                encounter=obj.Encounter;
                vm.EncounterStatus=obj.encounterStatus(encounter);
                if encounter.Closest.Valid
                    vm.ClosestIn=encounter.Closest.Time-snapshot.State.t;
                    vm.ClosestAltitude=encounter.Closest.Altitude;
                    vm.RelativeSpeed=encounter.Closest.Speed;
                    if encounter.Closest.IsPeriapsis, vm.ClosestLabel="近点高度"; end
                end
                vm.CaptureDV=encounter.Capture.BoundDeltaV;
                if encounter.Capture.Usable && encounter.Closest.Energy<0, vm.CaptureDV=0; end
                vm.CircularizationDV=encounter.Capture.CircularDeltaV;
                [eligible,reason]=obj.captureEligibility(snapshot,inputs);
                vm.CanCapture=~vm.Stale && canAnalyze && eligible;
                if obj.Kind=="coast"
                    vm.Hint=reason;
                    if vm.CanCapture, vm.Hint="在预计近点建立减速节点，再自行对准并点火。"; end
                end
            end
            if vm.Stale
                vm.Status="飞行或节点已变化，请更新预测";
                vm.CanDepart=false; vm.CanCapture=false;
            end
        end

        function plan=departure(obj,snapshot,settings,livePlan)
            if nargin<4, livePlan=[]; end
            vm=obj.describe(snapshot,settings,livePlan);
            if ~vm.CanDepart
                error('msp:TransferUnavailable','请先更新并选择可用的出发方案。');
            end
            plan=msp.ManeuverPlanner.create(snapshot, ...
                obj.Result.DepartureEpoch-snapshot.State.t,obj.Result.Components);
        end

        function plan=capture(obj,snapshot,settings,livePlan)
            if nargin<4, livePlan=[]; end
            vm=obj.describe(snapshot,settings,livePlan);
            if ~vm.CanCapture
                error('msp:TransferUnavailable','请在目标影响范围内更新当前飞行的近点预测。');
            end
            delay=obj.Encounter.Closest.Time-snapshot.State.t;
            reference=msp.ManeuverPlanner.create(snapshot,delay,zeros(3,1));
            components=reference.Basis'*obj.Encounter.Capture.DeltaVelocity;
            plan=msp.ManeuverPlanner.create(snapshot,delay,components);
        end
    end

    methods (Access=private)
        function remember(obj,snapshot,inputs,livePlan)
            obj.Inputs=inputs;
            obj.SnapshotSignature=obj.signature(snapshot);
            obj.LivePlanSignature=livePlan;
        end

        function yes=fresh(obj,snapshot,inputs,livePlan)
            yes=isequaln(obj.Inputs,inputs) && ...
                isequaln(obj.LivePlanSignature,livePlan) && ...
                isequaln(obj.SnapshotSignature,obj.signature(snapshot));
        end

        function [eligible,reason]=captureEligibility(obj,snapshot,inputs)
            eligible=false; reason="预测当前飞行轨迹后，可在近点建立捕获节点。";
            if obj.Kind~="coast" || isempty(obj.Encounter), return; end
            encounter=obj.Encounter;
            reference=msp.ReferenceFrame.navigation(snapshot);
            if ~encounter.StartsInsideSOI || reference.Id~=inputs.TargetId
                reason="进入目标影响范围后，再预测当前飞行轨迹。"; return;
            end
            if ~encounter.Closest.Valid || ~encounter.Closest.IsPeriapsis || ...
                    encounter.Closest.Time<=snapshot.State.t
                reason="尚未找到未来近点；继续接近目标后更新预测。"; return;
            end
            if ~encounter.Capture.Usable
                reason=string(encounter.Capture.Reason); return;
            end
            if encounter.Closest.Time-snapshot.State.t>msp.ManeuverPlanner.MaximumDelay
                reason="近点尚远；接近目标后再建立捕获节点。"; return;
            end
            eligible=true; reason="";
        end
    end

    methods (Static,Access=private)
        function inputs=inputs(settings)
            if ~isstruct(settings) || ~isscalar(settings) || ...
                    ~isfield(settings,'TargetId') || ~isfield(settings,'PeriapsisAltitude') || ...
                    ~(ischar(settings.TargetId) || (isstring(settings.TargetId) && isscalar(settings.TargetId))) || ...
                    ~isnumeric(settings.PeriapsisAltitude) || ~isreal(settings.PeriapsisAltitude) || ...
                    ~isscalar(settings.PeriapsisAltitude) || ~isfinite(settings.PeriapsisAltitude) || ...
                    settings.PeriapsisAltitude<0
                error('msp:InvalidTransfer','请选择目标并输入有效的近点高度。');
            end
            inputs=struct('TargetId',string(settings.TargetId), ...
                'PeriapsisAltitude',settings.PeriapsisAltitude);
        end

        function signature=signature(snapshot)
            signature=struct('World',snapshot.World,'Craft',snapshot.Craft,'State',struct());
            fields={'t','r','v','phase','stage','fuel','rcsFuel','engineDeltaV', ...
                'engineIgnited','referenceBodyId'};
            for k=1:numel(fields)
                field=fields{k};
                if isfield(snapshot.State,field), signature.State.(field)=snapshot.State.(field); end
            end
        end

        function plan=futurePlan(snapshot,livePlan)
            plan=[];
            if isempty(livePlan), return; end
            required={'Epoch','DeltaVelocity','SourceEpoch','SourceStage'};
            if ~isstruct(livePlan) || ~isscalar(livePlan) || ~all(isfield(livePlan,required)) || ...
                    ~isnumeric(livePlan.Epoch) || ~isreal(livePlan.Epoch) || ...
                    ~isscalar(livePlan.Epoch) || ~isfinite(livePlan.Epoch) || ...
                    ~isnumeric(livePlan.SourceEpoch) || ~isreal(livePlan.SourceEpoch) || ...
                    ~isscalar(livePlan.SourceEpoch) || ~isfinite(livePlan.SourceEpoch) || ...
                    ~isnumeric(livePlan.SourceStage) || ~isscalar(livePlan.SourceStage) || ...
                    livePlan.SourceStage~=snapshot.State.stage || snapshot.State.t<livePlan.SourceEpoch
                error('msp:TransferUnavailable','当前飞行状态与机动节点不一致，请重新建立节点。');
            end
            if livePlan.Epoch>=snapshot.State.t, plan=livePlan; end
        end

        function plans=futurePlans(snapshot,livePlans)
            if iscell(livePlans), plans=livePlans;
            else, plans=num2cell(livePlans); end
            required={'Epoch','DeltaVelocity','SourceEpoch','SourceStage'};
            previous=-Inf;
            for k=1:numel(plans)
                plan=plans{k};
                if ~isstruct(plan) || ~isscalar(plan) || ~all(isfield(plan,required)) || ...
                        ~isnumeric(plan.Epoch) || ~isreal(plan.Epoch) || ~isscalar(plan.Epoch) || ~isfinite(plan.Epoch) || ...
                        ~isnumeric(plan.SourceEpoch) || ~isreal(plan.SourceEpoch) || ~isscalar(plan.SourceEpoch) || ...
                        ~isfinite(plan.SourceEpoch) || plan.SourceEpoch>plan.Epoch || ...
                        ~isnumeric(plan.SourceStage) || ~isscalar(plan.SourceStage) || ...
                        plan.SourceStage~=snapshot.State.stage
                    error('msp:TransferUnavailable','机动队列与当前飞行配置不一致，请重新计算。');
                end
                epoch=plan.Epoch;
                if isfield(plan,'EffectiveEpoch'), epoch=plan.EffectiveEpoch; end
                if ~isnumeric(epoch) || ~isreal(epoch) || ~isscalar(epoch) || ~isfinite(epoch) || ...
                        epoch<snapshot.State.t || epoch<=previous
                    error('msp:TransferUnavailable','机动队列包含过期或次序不正确的节点。');
                end
                previous=epoch;
            end
        end

        function [canSearch,canAnalyze,searchReason,analyzeReason]=availability(snapshot,inputs)
            canSearch=false; canAnalyze=false;
            searchReason="离开发射台后，可在大气外搜索转移窗口。";
            analyzeReason="离开发射台后才能预测目标交会。";
            if string(snapshot.State.phase)~="flight", return; end
            world=snapshot.World;
            if isfield(world,'System')
                ids=string({world.System.Bodies.Id});
            else
                ids=msp.ReferenceFrame.homeId(world);
            end
            index=find(ids==inputs.TargetId,1);
            if isempty(index)
                searchReason="请选择当前世界中的目标天体。"; analyzeReason=searchReason; return;
            end
            canAnalyze=true; analyzeReason="";
            if ~isfield(world,'System') || ~msp.GravityModel.isNBody(world)
                searchReason="当前世界可预测环绕轨道；卫星转移需要多天体世界。"; return;
            end
            target=world.System.Bodies(index);
            reference=msp.ReferenceFrame.navigation(snapshot);
            if string(target.ParentId)~=reference.Id
                searchReason="可搜索前往当前参考天体直属卫星的转移窗口。"; return;
            end
            if msp.TrajectoryPredictor.boundaryAt(world,snapshot.State.t,snapshot.State.r).Kind~="none"
                searchReason="离开地表和大气层后可搜索转移窗口。"; return;
            end
            if inputs.PeriapsisAltitude<target.Atmosphere.Height+500
                searchReason="目标近点须高于地表与大气边界至少 500 m。"; return;
            end
            canSearch=true; searchReason="";
        end

        function text=encounterStatus(encounter)
            text=string(encounter.StatusText);
            if string(encounter.Status)=="bound", text="目标相对轨道：椭圆"; end
        end
    end
end
